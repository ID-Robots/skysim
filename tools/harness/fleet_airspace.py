#!/usr/bin/env python3
"""The gateway's airspace code watching a fleet_bench.py flight (TASK-3080).

fleet_bench.py --gateway-src starts this beside the autopilots. It runs the gateway's own
monitor, resolution engine, control service, telemetry keeper and vehicle connection from the
given source folder, on an empty SQLite database in memory (as the gateway's own tests do).
Nothing of them is copied, changed or re-implemented here, and their thresholds stay as they
are in that folder. The modules are found by the classes they define.

What stands in here is the far end of the vehicle connection, which on a drone is rosbridge and
MAVROS: one more MAVLink link to each autopilot (SITL's SERIAL1, TCP 5762 + 10 I), its messages
handed on as the MAVROS topics the gateway subscribes to, at the rate it asks for, and the
gateway's service calls and position targets handed back as MAVLink.

Files: --log gets the gateway's own alert and resolution lines (AIRSPACE_BENCH_LOG) and exists
from the moment the monitor watches; --feed gets every frame the gateway was given and one line
per monitor tick; --replay gives a recorded feed to the monitor again, at its recorded pace.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib
import json
import logging
import math
import os
import pkgutil
import re
import sys
import threading
import time
from collections.abc import Callable

OWNER = 1  # the one account every drone belongs to: the gateway compares an owner's own fleet
STREAM_HZ = 10.0  # MAVLink streams asked for; the gateway's subscriptions throttle them
ACK_TIMEOUT_S = 5.0  # MAVROS' own wait for a COMMAND_ACK

STATE, WAYPOINTS = "/mavros/state", "/mavros/mission/waypoints"
HOME, TARGET = "/mavros/home_position/home", "/mavros/setpoint_raw/target_global"
LATCHED = (HOME, WAYPOINTS)  # MAVROS gives a new subscriber the last one

MISSION_CURRENT = 42
# LOCAL_POSITION_NED, GLOBAL_POSITION_INT, VFR_HUD, POSITION_TARGET_GLOBAL_INT, EXTENDED_SYS_STATE
STREAMS = (32, 33, MISSION_CURRENT, 74, 87, 245)
CMD_SET_MESSAGE_INTERVAL, CMD_GET_HOME = 511, 410


# --- MAVLink <-> MAVROS -----------------------------------------------------------------------

def header(seconds: float) -> dict:
    return {"stamp": {"sec": int(seconds), "nanosec": int(seconds % 1 * 1e9)}, "frame_id": ""}


def ros_frames(msg, mode: str = "") -> list[tuple[str, dict]]:
    """The (topic, message) MAVROS publishes for one MAVLink message; `mode` names a heartbeat's."""
    kind = msg.get_type()
    if kind == "HEARTBEAT":
        return [(STATE, {"header": header(time.time()), "connected": True,
                         "armed": bool(msg.base_mode & 128), "guided": bool(msg.base_mode & 8),
                         "manual_input": bool(msg.base_mode & 64), "mode": mode,
                         "system_status": msg.system_status})]
    if kind == "EXTENDED_SYS_STATE":
        return [("/mavros/extended_state", {"header": header(time.time()),
                                            "vtol_state": msg.vtol_state,
                                            "landed_state": msg.landed_state})]
    if kind == "GLOBAL_POSITION_INT":
        return [("/mavros/global_position/global",
                 {"header": header(msg.time_boot_ms / 1e3), "latitude": msg.lat / 1e7,
                  "longitude": msg.lon / 1e7, "altitude": msg.alt / 1e3}),
                ("/mavros/global_position/rel_alt", {"data": msg.relative_alt / 1e3})]
    if kind == "LOCAL_POSITION_NED":  # NED -> ENU
        return [("/mavros/local_position/velocity_local",
                 {"header": header(msg.time_boot_ms / 1e3),
                  "twist": {"linear": {"x": msg.vy, "y": msg.vx, "z": -msg.vz}}})]
    if kind == "VFR_HUD":
        return [("/mavros/vfr_hud", {"header": header(time.time()), "airspeed": msg.airspeed,
                                     "groundspeed": msg.groundspeed, "heading": msg.heading,
                                     "throttle": msg.throttle / 100.0, "altitude": msg.alt,
                                     "climb": msg.climb})]
    if kind == "HOME_POSITION":
        return [(HOME, {"header": header(msg.time_usec / 1e6),
                        "geo": {"latitude": msg.latitude / 1e7, "longitude": msg.longitude / 1e7,
                                "altitude": msg.altitude / 1e3}})]
    if kind == "POSITION_TARGET_GLOBAL_INT":
        return [(TARGET, {"header": header(msg.time_boot_ms / 1e3),
                          "coordinate_frame": msg.coordinate_frame, "type_mask": msg.type_mask,
                          "latitude": msg.lat_int / 1e7, "longitude": msg.lon_int / 1e7,
                          "altitude": msg.alt})]
    return []


def waypoint_list(items: list, current: int) -> dict:
    """MAVROS' WaypointList from the MISSION_ITEM_INTs read off the autopilot."""
    return {"current_seq": current, "waypoints": [
        {"frame": m.frame, "command": m.command, "is_current": m.seq == current,
         "autocontinue": bool(m.autocontinue), "param1": m.param1, "param2": m.param2,
         "param3": m.param3, "param4": m.param4, "x_lat": m.x / 1e7, "y_long": m.y / 1e7,
         "z_alt": m.z} for m in items]}


class Vehicle:
    """One drone's end of its gateway connection: the socket the connection sends on."""

    is_expired = False
    url = "mavlink"

    def __init__(self, drone: int, connection, record: Callable[[dict], None]):
        self.drone, self.connection, self.record = drone, connection, record
        self.mav = None
        self.throttle_s: dict[str, float] = {}
        self.sent_at: dict[str, float] = {}
        self.latched: dict[str, dict] = {}
        self.acks: dict[int, tuple[dict, float]] = {}  # MAV_CMD -> (service call, give up at)
        self.items: dict[int, object] = {}
        self.count: int | None = None
        self.current = 0
        self.asked_at = -math.inf
        connection.ws = self
        connection.on_open(self)

    # --- to the gateway

    def deliver(self, topic: str, msg: dict) -> None:
        self.connection.on_message(self, json.dumps({"op": "publish", "topic": topic, "msg": msg}))

    def publish(self, topic: str, msg: dict) -> None:
        """As rosbridge: nothing unsubscribed, and nothing sooner than the subscription's throttle."""
        if topic in LATCHED:
            self.latched[topic] = msg
        now = time.monotonic()
        if (topic not in self.throttle_s
                or now - self.sent_at.get(topic, -math.inf) < self.throttle_s[topic]):
            return
        self.sent_at[topic] = now
        self.record({"w": round(time.time(), 3), "drone": self.drone, "topic": topic, "msg": msg})
        self.deliver(topic, msg)

    def answer(self, call: dict, values: dict, result: bool = True) -> None:
        self.connection.on_message(self, json.dumps(
            {"op": "service_response", "id": call.get("id"), "service": call["service"],
             "values": values, "result": result}))

    # --- from the gateway

    def close(self) -> None:
        pass

    def send(self, text: str) -> None:
        op = json.loads(text)
        topic = op.get("topic")
        if op["op"] == "subscribe":
            asked = op.get("throttle_rate", 0) / 1000.0
            self.throttle_s[topic] = min(asked, self.throttle_s.get(topic, math.inf))
            if topic in self.latched:
                self.sent_at.pop(topic, None)
                self.publish(topic, self.latched[topic])
        elif op["op"] == "unsubscribe":
            self.throttle_s.pop(topic, None)
        elif op["op"] == "call_service":
            self.call(op)
        elif op["op"] == "publish" and topic == "/mavros/setpoint_raw/global":
            if self.mav is None:
                raise ConnectionError(f"drone {self.drone}: no autopilot")
            p = op["msg"]
            self.mav.mav.set_position_target_global_int_send(
                0, self.mav.target_system, 1, p["coordinate_frame"], p["type_mask"],
                round(p["latitude"] * 1e7), round(p["longitude"] * 1e7), p["altitude"],
                0, 0, 0, 0, 0, 0, 0, 0)

    def call(self, op: dict) -> None:
        service, args = op["service"], op.get("args") or {}
        if self.mav is None:
            self.answer(op, {}, result=False)
        elif service == "/mavros/set_mode":  # MAVROS answers once SET_MODE has gone out
            number = self.mav.mode_mapping().get(args["custom_mode"])
            if number is not None:
                self.mav.mav.set_mode_send(self.mav.target_system, 1, number)
            self.answer(op, {"mode_sent": number is not None})
        elif service == "/mavros/cmd/command":
            self.command(op, int(args["command"]), *(args[f"param{i}"] for i in range(1, 8)))
        elif service == "/mavros/home_position/req_update":
            self.command(op, CMD_GET_HOME)
        else:  # not a service this stand-in offers: refused, as rosbridge refuses an unknown one
            self.answer(op, {}, result=False)

    def command(self, op: dict, number: int, *params: float) -> None:
        if number in self.acks:  # one of a kind at a time: its ack names no caller
            self.answer(op, {"success": False, "result": 1})  # 1: temporarily rejected
            return
        self.acks[number] = (op, time.monotonic() + ACK_TIMEOUT_S)
        self.command_long(number, *params)

    def command_long(self, number: int, *params: float) -> None:
        p = [*params, *[0.0] * (7 - len(params))]
        self.mav.mav.command_long_send(self.mav.target_system, 1, number, 0, *p)

    # --- the autopilot

    def ask_mission(self) -> None:
        """The next message of a mission download: its size, then each item not here yet."""
        self.asked_at = time.monotonic()
        if self.count is None:
            self.mav.mav.mission_request_list_send(self.mav.target_system, 1)
        else:
            seq = next(i for i in range(self.count) if i not in self.items)
            self.mav.mav.mission_request_int_send(self.mav.target_system, 1, seq)

    def mission_known(self) -> bool:
        return self.count is not None and len(self.items) == self.count

    def fly(self) -> None:
        """Read the autopilot until the process ends."""
        from pymavlink import mavutil
        link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5762 + 10 * self.drone}", retries=30,
                                          source_system=1, source_component=191)  # as MAVROS

        def gone() -> None:  # pymavlink only prints it, and reads on
            raise ConnectionError(f"the link to instance {self.drone} closed")

        link.handle_eof = gone
        while link.recv_match(type="HEARTBEAT", blocking=True, timeout=5) is None:
            pass
        link.target_system = 1
        self.mav = link
        for message in STREAMS:
            self.command_long(CMD_SET_MESSAGE_INTERVAL, message, 1e6 / STREAM_HZ)
        while True:
            now = time.monotonic()
            for number in [n for n, (_, until) in list(self.acks.items()) if now > until]:
                self.answer(self.acks.pop(number)[0], {"success": False, "result": 0})
            if not self.mission_known() and now - self.asked_at > 1.0:
                self.ask_mission()
            msg = link.recv_match(blocking=True, timeout=0.2)
            if msg is not None and msg.get_srcComponent() == 1:
                self.take(msg, mavutil.mode_mapping_acm)

    def take(self, msg, modes: dict[int, str]) -> None:
        kind = msg.get_type()
        if kind == "COMMAND_ACK":
            if msg.command in self.acks and msg.result != 5:  # 5: in progress
                self.answer(self.acks.pop(msg.command)[0],
                            {"success": msg.result == 0, "result": msg.result})
        elif kind == "MISSION_COUNT":
            self.count = msg.count
            if self.mission_known():  # an empty one, or its size told twice
                self.publish_mission()
            else:
                self.ask_mission()
        elif kind == "MISSION_ITEM_INT" and not self.mission_known():
            self.items[msg.seq] = msg
            if self.mission_known():
                self.mav.mav.mission_ack_send(self.mav.target_system, 1, 0)
                self.publish_mission()
            else:
                self.ask_mission()
        elif kind == "MISSION_CURRENT":
            if msg.seq != self.current:  # MAVROS publishes its list again when this moves
                self.current = msg.seq
                if self.mission_known():
                    self.publish_mission()
        else:
            for topic, frame in ros_frames(msg, modes.get(getattr(msg, "custom_mode", -1), "")):
                self.publish(topic, frame)

    def publish_mission(self) -> None:
        self.publish(WAYPOINTS, waypoint_list([self.items[i] for i in range(self.count)],
                                              self.current))


# --- the gateway ------------------------------------------------------------------------------

def find_class(root: str, name: str) -> str:
    """The dotted name of the one module of the source folder that defines class `name`."""
    found = []
    for package in sorted(os.listdir(root)):
        if not os.path.exists(os.path.join(root, package, "__init__.py")):
            continue
        for folder, dirs, files in os.walk(os.path.join(root, package)):
            dirs[:] = [d for d in dirs if not d.startswith((".", "__"))]
            for file in files:
                path = os.path.join(folder, file)
                if file.endswith(".py"):
                    with open(path, encoding="utf-8") as f:
                        if re.search(rf"^class {name}\b", f.read(), re.M):
                            found.append(os.path.relpath(path, root)[:-3].replace(os.sep, "."))
    if len(found) != 1:
        raise SystemExit(f"fleet_airspace: {len(found)} modules in the gateway source define "
                         f"{name}, expected one: is this a gateway with the airspace monitor?")
    return found[0]


class Errors(logging.Handler):
    """Counts what the gateway logs as an error: a pass that failed raises no alert."""

    def __init__(self):
        super().__init__(logging.ERROR)
        self.count = 0

    def emit(self, record: logging.LogRecord) -> None:
        self.count += 1


class Gateway:
    """The gateway's airspace services over an in-memory database that holds one owner's drones."""

    def __init__(self, root: str, log: str, drones: list[int], record: Callable[[dict], None]):
        for key in [k for k in os.environ if k.startswith(("AIRSPACE_", "SKYSIM_"))]:
            del os.environ[key]  # the source's own thresholds, whatever this shell has set
        os.environ.update(AIRSPACE_ENABLED="true", AIRSPACE_BENCH_LOG=log,
                          DEPLOYMENT_ENVIRONMENT="local")
        self.where = find_class(root, "AirspaceMonitor")
        self.root = root
        sys.path.insert(1, os.path.join(root, self.where.split(".")[0]))

        def module(name: str):
            return importlib.import_module(find_class(root, name))

        monitor, control = module("AirspaceMonitor"), module("DroneControlService")
        self.db, self.settings = monitor.db, monitor.settings
        models = sys.modules[monitor.Drone.__module__.rpartition(".")[0]]
        for m in pkgutil.iter_modules(models.__path__):  # every table, for the foreign keys
            importlib.import_module(f"{models.__name__}.{m.name}")

        from flask import Flask
        self.app = Flask("fleetbench")
        self.app.config["SQLALCHEMY_DATABASE_URI"] = "sqlite:///:memory:"
        self.db._engine_options = {}  # they are Postgres'
        self.db.init_app(self.app)
        db = self.db
        self.control = control.DroneControlService(control.DroneService(db),
                                                   control.MissionService(db))
        fences = module("GeofenceService").GeofenceService(db)
        self.service = module("AirspaceService").AirspaceService(
            self.control.drone_service, self.control.mission_service, fences, self.control)
        self.monitor = monitor.AirspaceMonitor(self.service, self.control, fences)
        self.keeper = module("LiveTelemetryKeeper").LiveTelemetryKeeper(self.control)
        with self.app.app_context():
            db.create_all()
            for i in drones:  # a drone's id is its SITL instance: fleet_bench.py knows it by that
                db.session.add(monitor.Drone(id=i, user_id=OWNER, name=f"bench-{i}",
                                             mac=f"bench-{i}", ip=f"bench-{i}", port=0,
                                             type="sitl", vehicle_type="copter"))
            db.session.commit()
        self.vehicles = {}
        for i in drones:
            connection = control.Connection("fleetbench", i, force_direct=True)
            self.vehicles[i] = Vehicle(i, connection, record)
            self.control.drone_mapping[i] = {"connection": connection, "owner_id": OWNER}

    def about(self) -> dict:
        """What is watching: its thresholds, and a digest of the airspace package it came from."""
        digest = hashlib.sha256()
        folder = os.path.join(self.root, *self.where.split(".")[:-1])
        for file in sorted(os.listdir(folder)):
            if file.endswith(".py"):
                with open(os.path.join(folder, file), "rb") as f:
                    digest.update(f.read())
        s = self.settings
        return {"source_sha256": digest.hexdigest()[:12], "tick_s": s.AIRSPACE_TICK_S,
                "lookahead_s": s.AIRSPACE_LOOKAHEAD_S, "pz_h_m": s.AIRSPACE_PZ_H_M,
                "pz_v_m": s.AIRSPACE_PZ_V_M}

    def watching(self) -> bool:
        """Every drone is read, and its mission is known."""
        self.keeper.tick()
        with self.app.app_context():
            read = self.monitor.read_fleet(time.time())
        return len(read) == len(self.vehicles) and all(
            v.connection.queues.get(WAYPOINTS) for v in self.vehicles.values())

    def tick(self, approve: bool) -> dict:
        """One pass of the monitor, and then the operator's yes to what it proposed."""
        begun = time.time()
        self.keeper.tick()
        with self.app.app_context():
            fleet = self.monitor.read_fleet(begun)
            self.monitor.evaluate(fleet, begun)
            if approve:
                for row in self.service.resolutions(OWNER, ("proposed",)):
                    self.service.answer_resolution(OWNER, row.id, approve=True)
        readings = [o.reading for o in fleet]
        return {"read": len(readings), "in_air": sum(r.in_air for r in readings),
                "planned": sum(bool(r.plan) for r in readings),
                "took_s": round(time.time() - begun, 3)}


def replay(rows: list[dict], vehicles: dict[int, Vehicle], failed: list[str]) -> None:
    begun, first = time.monotonic(), rows[0]["w"]
    try:
        for r in rows:
            time.sleep(max(0.0, begun + r["w"] - first - time.monotonic()))
            v = vehicles[r["drone"]]
            v.record({"w": round(time.time(), 3), "drone": r["drone"], "topic": r["topic"], "msg": r["msg"]})
            v.deliver(r["topic"], r["msg"])
    except Exception as e:  # a recording that cannot be played is no recording played to its end
        failed.append(f"{type(e).__name__}: {e}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--gateway-src", required=True, help="gateway source folder")
    ap.add_argument("--log", default="", help="alert and resolution lines (AIRSPACE_BENCH_LOG)")
    ap.add_argument("--feed", default="", help="record what the gateway is given here")
    ap.add_argument("--instances", default="", help="SITL instances, comma-separated")
    ap.add_argument("--replay", default="", help="a recorded --feed instead of autopilots")
    ap.add_argument("--apply-fixes", action="store_true",
                    help="approve every resolution as soon as it is proposed")
    ap.add_argument("--check", action="store_true", help="load the gateway, print what it is, exit")
    args = ap.parse_args()
    if args.replay and args.apply_fixes:
        ap.error("--apply-fixes needs autopilots to fly them; a --replay has none")
    root = os.path.abspath(args.gateway_src)
    sys.dont_write_bytecode = True  # the source folder is only read
    sys.path.insert(1, root)
    from gevent import monkey  # the gateway runs under gevent: its commands wait in greenlets
    monkey.patch_all()
    logging.basicConfig(level=logging.INFO, stream=sys.stdout,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    errors = Errors()
    logging.getLogger().addHandler(errors)

    rows = []
    if args.replay:
        with open(args.replay) as f:
            rows = [r for r in map(json.loads, f) if "topic" in r]
        if not rows:
            ap.error(f"--replay {args.replay}: no recorded frames in it")
    drones = sorted({r["drone"] for r in rows}) or [int(i) for i in args.instances.split(",") if i]
    feed = open(args.feed, "w", buffering=1) if args.feed else None

    def record(row: dict) -> None:
        if feed is not None:
            feed.write(json.dumps(row) + "\n")

    log = os.path.abspath(args.log) if args.log else ""
    gateway = Gateway(root, log, drones, record)
    if args.check:
        print(json.dumps(gateway.about()), flush=True)
        os._exit(0)  # its connections' sender threads would keep the process for a second

    failed: list[str] = []
    if rows:
        playing = [threading.Thread(target=replay, args=(rows, gateway.vehicles, failed), daemon=True)]
    else:
        playing = [threading.Thread(target=v.fly, daemon=True) for v in gateway.vehicles.values()]
    for t in playing:
        t.start()
    parent = os.getppid()

    def going() -> bool:  # to the end of the recording, or while every link and the bench live
        return all(t.is_alive() for t in playing) and os.getppid() == parent

    while not gateway.watching():
        if not going():  # no ready file: the bench must not start a mission nobody watches
            print("stopped before every drone was read: "
                  + (f"the recording failed ({failed[0]})" if failed else
                     "the recording is over" if rows else "a link or the bench is gone"), flush=True)
            os._exit(1)
        time.sleep(0.2)
    open(log or os.devnull, "a").close()  # from here a line that is not there is an alert not raised
    print(f"watching {len(drones)} drones: {json.dumps(gateway.about())}", flush=True)
    while going():
        begun = time.monotonic()
        row = gateway.tick(args.apply_fixes)
        record({"w": round(time.time(), 3), "tick": {**row, "errors": errors.count}})
        time.sleep(max(0.05, gateway.monitor.tick_seconds() - (time.monotonic() - begun)))
    print("stopped: " + (f"the recording failed ({failed[0]})" if failed else
                         "the recording is over" if rows else "a link or the bench is gone"), flush=True)
    sys.stdout.flush()
    os._exit(0 if rows and not failed else 1)


if __name__ == "__main__":
    sys.exit(main())
