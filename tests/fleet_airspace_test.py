#!/usr/bin/env python3
"""Tests of the gateway's airspace code in the fleet bench (TASK-3080): fleet_airspace.py and
fleet_bench.py --gateway-src.

The gateway is not in this repository. A recorded head-on flight (what the adapter gave the
gateway in a real run, tests/fixtures/airspace_head_on_feed.jsonl) is played through the adapter
to a stub gateway written here: that proves the adapter, not the gateway's prediction. With
FLEETBENCH_GATEWAY_SRC=<gateway source> and FLEETBENCH_GATEWAY_PYTHON=<python with its
requirements> the same recording is played to the real one as well. No simulator.
Run: python3 tests/fleet_airspace_test.py
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import os
import subprocess
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
HARNESS = os.path.join(HERE, "..", "tools", "harness")
FEED = os.path.join(HERE, "fixtures", "airspace_head_on_feed.jsonl")
sys.path.insert(0, HARNESS)
try:
    import pymavlink.mavutil  # noqa: F401
except ImportError:  # nothing here talks MAVLink
    _pkg = types.ModuleType("pymavlink")
    _pkg.mavutil = types.ModuleType("pymavlink.mavutil")
    sys.modules["pymavlink"], sys.modules["pymavlink.mavutil"] = _pkg, _pkg.mavutil
import fleet_airspace as fa  # noqa: E402
import fleet_bench as fb  # noqa: E402
import fleet_metrics as fm  # noqa: E402

# The least a gateway source folder must offer the adapter. Its monitor only extrapolates two
# velocities: the real one is the gateway's.
STUB = {
    "flask.py": """
import contextlib
class Flask:
    def __init__(self, name): self.config = {}
    def app_context(self): return contextlib.nullcontext()
""",
    "gevent.py": "import types\nmonkey = types.SimpleNamespace(patch_all=lambda: None)\n",
    "stubgw/__init__.py": "",
    "stubgw/models/__init__.py": "",
    "stubgw/models/vehicles.py": """
class Drone:
    def __init__(self, **columns): self.__dict__.update(columns)
""",
    "stubgw/everything.py": """
import datetime, json, os, types
from stubgw.models.vehicles import Drone
settings = types.SimpleNamespace(AIRSPACE_TICK_S=0.5, AIRSPACE_LOOKAHEAD_S=30.0,
                                 AIRSPACE_PZ_H_M=30.0, AIRSPACE_PZ_V_M=15.0)
session = types.SimpleNamespace(add=lambda row: None, commit=lambda: None)
db = types.SimpleNamespace(init_app=lambda app: None, create_all=lambda: None, session=session)
class Connection:
    def __init__(self, ip, port, force_direct): self.queues = {}
    def on_open(self, ws): pass
    def on_message(self, ws, text):
        op = json.loads(text)
        if op["op"] == "publish": self.queues[op["topic"]] = [op["msg"]]
class DroneService:
    def __init__(self, db): pass
class MissionService(DroneService): pass
class GeofenceService(DroneService): pass
class DroneControlService:
    def __init__(self, drones, missions):
        self.drone_service, self.mission_service, self.drone_mapping = drones, missions, {}
class LiveTelemetryKeeper:
    def __init__(self, control): self.control = control
    def tick(self):
        for entry in self.control.drone_mapping.values():
            entry["connection"].ws.send(json.dumps({"op": "subscribe", "topic": "/mavros/state"}))
class AirspaceService:
    def __init__(self, *services): pass
class AirspaceMonitor:
    def __init__(self, service, control, fences): self.control, self.told = control, False
    def tick_seconds(self): return settings.AIRSPACE_TICK_S
    def read_fleet(self, now):
        fleet = []
        for i, entry in self.control.drone_mapping.items():
            q = entry["connection"].queues
            if "/mavros/state" in q and "/mavros/global_position/global" in q:
                fix = q["/mavros/global_position/global"][-1]
                v = q["/mavros/local_position/velocity_local"][-1]["twist"]["linear"]
                plan = q["/mavros/state"][-1]["mode"] == "AUTO" and q["/mavros/mission/waypoints"]
                fleet.append(types.SimpleNamespace(reading=types.SimpleNamespace(
                    drone_id=i, east=fix["longitude"] * 82500.0, ve=v["x"], in_air=True, plan=plan)))
        return fleet
    def evaluate(self, fleet, now):
        a, b = (o.reading for o in fleet)
        closing = (b.ve - a.ve) * (1 if a.east > b.east else -1)
        if self.told or closing <= 0 or abs(a.east - b.east) / closing > 30: return
        self.told = True
        with open(os.environ["AIRSPACE_BENCH_LOG"], "a") as f:
            f.write(json.dumps({"ts": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                                "type": "alert", "id": 1, "level": "warning", "kind": "drone",
                                "drone_ids": sorted([a.drone_id, b.drone_id]), "state": "active",
                                "t_to_cpa_s": abs(a.east - b.east) / closing}) + "\\n")
""",
}


class RecordedHeadOn(unittest.TestCase):
    """The recorded vehicle states in, alert lines the bench reads and scores out."""

    def play(self, src: str, python: str) -> tuple[list[dict], list[dict]]:
        with tempfile.TemporaryDirectory(prefix="fleetbench-test-") as tmp:
            log, feed = os.path.join(tmp, "alerts.jsonl"), os.path.join(tmp, "feed.jsonl")
            out = subprocess.run([python, os.path.join(HARNESS, "fleet_airspace.py"),
                                  "--gateway-src", src, "--replay", FEED, "--log", log,
                                  "--feed", feed], capture_output=True, text=True, timeout=60)
            self.assertEqual(out.returncode, 0, out.stdout[-2000:] + out.stderr[-2000:])
            with open(log) as f, open(feed) as g:
                return fm.load_alerts(f), fm.load_alerts(g)

    def stub(self, tmp: str) -> str:
        src = os.path.join(tmp, "gw")
        for name, text in STUB.items():
            os.makedirs(os.path.dirname(os.path.join(src, name)), exist_ok=True)
            with open(os.path.join(src, name), "w") as f:
                f.write(text)
        return src

    def replay_rows(self, rows: list[dict]) -> tuple[int, bool, str]:
        """(exit status, ready file written, output) of a replay of ``rows`` through the stub."""
        with tempfile.TemporaryDirectory(prefix="fleetbench-test-") as tmp:
            rec, log = os.path.join(tmp, "rec.jsonl"), os.path.join(tmp, "alerts.jsonl")
            with open(rec, "w") as f:
                f.writelines(json.dumps(r) + "\n" for r in rows)
            out = subprocess.run([sys.executable, os.path.join(HARNESS, "fleet_airspace.py"),
                                  "--gateway-src", self.stub(tmp), "--replay", rec, "--log", log],
                                 capture_output=True, text=True, timeout=60)
            return out.returncode, os.path.exists(log), out.stdout + out.stderr

    def test_a_recording_that_never_shows_every_drone_writes_no_ready_file(self):
        with open(FEED) as f:
            rows = [r for r in map(json.loads, f) if r.get("topic") == "/mavros/state"]
        status, ready, out = self.replay_rows(rows)
        self.assertEqual((status, ready), (1, False), out[-2000:])
        self.assertIn("stopped before every drone was read", out)

    def test_an_empty_recording_is_refused(self):
        with open(FEED) as f:
            ticks = [r for r in map(json.loads, f) if "topic" not in r]
        for rows in ([], ticks):
            status, ready, out = self.replay_rows(rows)
            self.assertEqual((status, ready), (2, False), out[-2000:])
            self.assertIn("no recorded frames", out)

    def test_a_recording_that_cannot_be_played_is_a_failure(self):
        with open(FEED) as f:
            rows = [r for r in map(json.loads, f) if "topic" in r]
        status, ready, out = self.replay_rows([*rows, {"w": rows[-1]["w"] + 0.1, "drone": 120, "topic": "/x"}])
        self.assertEqual(status, 1, out[-2000:])
        self.assertIn("the recording failed", out)

    def check(self, src: str, python: str) -> None:
        alerts, feed = self.play(src, python)
        pair = [a for a in alerts if a["type"] == "alert" and a["kind"] == "drone"]
        self.assertTrue(pair, "the head-on pair raised no alert")
        self.assertEqual({tuple(a["drone_ids"]) for a in pair}, {(120, 121)})
        self.assertIn("warning", {a["level"] for a in pair})
        ticks = [r["tick"] for r in feed if "tick" in r]
        self.assertTrue(ticks)
        with open(FEED) as f:  # the replayed frames are in the output feed too, so it can be replayed
            self.assertEqual(sum(1 for r in feed if "topic" in r), sum("topic" in json.loads(r) for r in f))
        self.assertEqual({(t["read"], t["errors"]) for t in ticks}, {(2, 0)})
        self.assertEqual(ticks[-1]["planned"], 2)  # both routes were read once they flew them
        # The bench's own scoring of those lines: the crash of that flight, seen from the first.
        first = fm.parse_ts(pair[0]["ts"])
        crash = fm.Event("midair", ("A", "B"), 15.0, 15.0)
        score = fm.score_alerts(alerts, [crash], fm.TimeMap([(first - 1, 0.0), (first, 1.0)]),
                                {"120": "A", "121": "B"}, 30.0, 0.0, 60.0)
        self.assertEqual((score["predicted"], score["missed"], score["false_alarms"]), (1, 0, 0))
        self.assertEqual(score["unmatched_drone_ids"], [])
        self.assertAlmostEqual(score["per_event"][0]["lead_s"], 14.0, places=1)

    def test_through_a_stub_gateway(self):
        with tempfile.TemporaryDirectory(prefix="fleetbench-stub-") as src:
            for name, text in STUB.items():
                os.makedirs(os.path.dirname(os.path.join(src, name)), exist_ok=True)
                with open(os.path.join(src, name), "w") as f:
                    f.write(text)
            self.check(src, sys.executable)

    @unittest.skipUnless(os.environ.get("FLEETBENCH_GATEWAY_SRC"), "no gateway source given")
    def test_through_the_real_gateway(self):
        self.check(os.environ["FLEETBENCH_GATEWAY_SRC"],
                   os.environ.get("FLEETBENCH_GATEWAY_PYTHON", sys.executable))

    def test_a_folder_that_is_no_gateway_is_refused(self):
        with tempfile.TemporaryDirectory() as src, self.assertRaises(SystemExit):
            fa.find_class(src, "AirspaceMonitor")


class PublicCommand(unittest.TestCase):
    def test_alerts_of_another_file_and_a_watched_flight_are_refused_together(self):
        import contextlib
        import io
        from unittest import mock

        argv = ["fleet_bench.py", "--sim-image", "x", "--sitl-image", "x", "--tiles", "",
                "--gateway-src", HERE, "--alerts", "a.jsonl"]
        err = io.StringIO()
        with mock.patch.object(sys, "argv", argv), contextlib.redirect_stderr(err), \
                self.assertRaises(SystemExit) as done:
            fb.main()
        self.assertEqual(done.exception.code, 2, err.getvalue()[-1000:])
        self.assertIn("a watched flight scores its own alerts", err.getvalue())

    def test_a_short_gateway_path_is_replaced_as_a_whole_word_only(self):
        args = argparse.Namespace(sitl_image="", sim_image="", gateway_src="gw", gateway_python="gw-venv/bin/python")
        words = ["--gateway-src", "gw", "--gateway-python", "gw-venv/bin/python", "gw/sub", "--out", "x.gw"]
        self.assertEqual([fb.public_arg(w, args) for w in words],
                         ["--gateway-src", "<gateway source>", "--gateway-python", "<gateway python>",
                          "<gateway source>/sub", "--out", "x.gw"])
        args.gateway_src, args.gateway_python = ".", "./venv/bin/python"
        self.assertEqual(fb.public_arg("a.b", args), "a.b")
        self.assertEqual(fb.public_arg("./venv/bin/python", args), "<gateway python>")
        self.assertEqual(fb.public_arg("--gateway-src=./gw", argparse.Namespace(
            sitl_image="", sim_image="", gateway_src="./gw", gateway_python="/srv/venv/bin/python")),
            "--gateway-src=<gateway source>")
        self.assertEqual(fb.public_arg("--gateway-python=/srv/venv/bin/python", argparse.Namespace(
            sitl_image="", sim_image="", gateway_src="./gw", gateway_python="/srv/venv/bin/python")),
            "--gateway-python=<gateway python>")


class Msg(types.SimpleNamespace):
    def get_type(self) -> str:
        return self.kind


class Mavros(unittest.TestCase):
    """The vehicle end of the gateway's connection: MAVLink to MAVROS topics and back."""

    def setUp(self):
        self.heard, self.sent = [], []

        def sender(name: str):
            return lambda *a: self.sent.append((name, a))

        self.vehicle = fa.Vehicle(120, types.SimpleNamespace(
            on_open=lambda ws: None, on_message=lambda ws, text: self.heard.append(json.loads(text))),
            lambda row: None)
        self.vehicle.mav = types.SimpleNamespace(
            target_system=1, mode_mapping=lambda: {"AUTO": 3, "GUIDED": 4},
            mav=types.SimpleNamespace(**{n: sender(n) for n in (
                "set_mode_send", "command_long_send", "set_position_target_global_int_send",
                "mission_ack_send", "mission_request_int_send")}))

    def call(self, service: str, **args) -> None:
        self.vehicle.send(json.dumps({"op": "call_service", "id": "1-1", "service": service,
                                      "args": args}))

    def test_velocity_is_east_north_up(self):
        (_, msg), = fa.ros_frames(Msg(kind="LOCAL_POSITION_NED", time_boot_ms=1500, vx=1.0, vy=2.0,
                                      vz=-3.0))
        self.assertEqual(msg["twist"]["linear"], {"x": 2.0, "y": 1.0, "z": 3.0})
        self.assertEqual(msg["header"]["stamp"], {"sec": 1, "nanosec": 500000000})

    def test_position_height_and_state(self):
        frames = dict(fa.ros_frames(Msg(kind="GLOBAL_POSITION_INT", time_boot_ms=0, lat=421403890,
                                        lon=247645490, alt=201000, relative_alt=40500)))
        self.assertAlmostEqual(frames["/mavros/global_position/global"]["latitude"], 42.140389)
        self.assertEqual(frames["/mavros/global_position/rel_alt"], {"data": 40.5})
        (_, state), = fa.ros_frames(Msg(kind="HEARTBEAT", base_mode=128, system_status=4), "AUTO")
        self.assertEqual((state["armed"], state["mode"]), (True, "AUTO"))

    def test_only_what_is_subscribed_and_no_faster(self):
        self.vehicle.publish("/t", {"data": 1})
        self.assertEqual(self.heard, [])
        self.vehicle.send(json.dumps({"op": "subscribe", "topic": "/t", "throttle_rate": 60000}))
        self.vehicle.publish("/t", {"data": 2})
        self.vehicle.publish("/t", {"data": 3})
        self.assertEqual([h["msg"]["data"] for h in self.heard], [2])

    def test_the_route_is_read_off_the_autopilot_and_follows_its_current_item(self):
        self.vehicle.send(json.dumps({"op": "subscribe", "topic": fa.WAYPOINTS}))
        self.vehicle.take(Msg(kind="MISSION_COUNT", count=2), {})
        for seq in (0, 1):
            self.vehicle.take(Msg(kind="MISSION_ITEM_INT", seq=seq, frame=6, command=16, x=421403890,
                                  y=247645490, z=40.0, autocontinue=1, param1=0, param2=0, param3=0,
                                  param4=0), {})
        self.vehicle.take(Msg(kind="MISSION_CURRENT", seq=1), {})
        self.assertEqual([h["msg"]["current_seq"] for h in self.heard], [0, 1])
        self.assertAlmostEqual(self.heard[1]["msg"]["waypoints"][1]["x_lat"], 42.140389)

    def test_a_command_is_answered_with_the_autopilots_ack(self):
        params = {f"param{i}": float(i) for i in range(1, 8)}
        self.call("/mavros/cmd/command", command=176, **params)
        self.assertEqual(self.heard, [])  # not before the autopilot has answered
        self.vehicle.take(Msg(kind="COMMAND_ACK", command=176, result=4), {})
        self.assertEqual(self.heard[0]["values"], {"success": False, "result": 4})
        self.assertEqual(self.sent[0][1][2:], (176, 0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0))

    def test_a_second_command_of_a_kind_still_unanswered_is_refused(self):
        params = {f"param{i}": 0.0 for i in range(1, 8)}
        self.call("/mavros/cmd/command", command=176, **params)
        self.call("/mavros/cmd/command", command=176, **params)
        self.assertEqual([h["values"]["success"] for h in self.heard], [False])
        self.vehicle.take(Msg(kind="COMMAND_ACK", command=176, result=0), {})
        self.assertEqual([h["values"]["success"] for h in self.heard], [False, True])

    def test_an_empty_mission_and_a_repeated_count(self):
        self.vehicle.send(json.dumps({"op": "subscribe", "topic": fa.WAYPOINTS}))
        for _ in range(2):
            self.vehicle.take(Msg(kind="MISSION_COUNT", count=0), {})
        self.assertEqual(self.heard[0]["msg"]["waypoints"], [])

    def test_mode_target_and_an_unknown_service(self):
        self.call("/mavros/set_mode", custom_mode="AUTO")
        self.assertEqual((self.sent[-1][1][2], self.heard[-1]["values"]), (3, {"mode_sent": True}))
        self.vehicle.send(json.dumps({"op": "publish", "topic": "/mavros/setpoint_raw/global", "msg": {
            "coordinate_frame": 6, "type_mask": 3576, "latitude": 42.140389, "longitude": 24.764549,
            "altitude": 63.75}}))
        name, args = self.sent[-1]
        self.assertEqual(name, "set_position_target_global_int_send")
        self.assertEqual(args[3:8], (6, 3576, 421403890, 247645490, 63.75))
        self.call("/mavros/param/set")
        self.assertIs(self.heard[-1]["result"], False)


class BenchScoresItsOwnRun(unittest.TestCase):
    """analyse() of a finished run directory: two drones that meet at t+10 s."""

    def run_dir(self, tmp: str, airspace: dict | None, alert_at: float | None,
                cleared_at: float | None = None) -> dict:
        def write(name: str, rows: list[dict]) -> None:
            with open(os.path.join(tmp, name), "w") as f:
                f.writelines(json.dumps(r) + "\n" for r in rows)

        drones = [{"name": n, "index": i, "instance": 120 + i, "home_ned": [0, 0], "finished_t": None}
                  for i, n in enumerate("AB")]
        rec = {"scenario": {"name": "head-on"}, "drones": drones, "t0": 0.0, "t_end": 20.0,
               "wall_setup_s": 1.0, "wall_mission_s": 20.0}
        if airspace is not None:
            rec["airspace"] = airspace
        write("run.json", [rec])
        write("polls.jsonl", [{"w": 1000.0 + t, "t": float(t), "c": {n: [int(t >= 10), 0, 0] for n in "AB"}}
                              for t in range(21)])
        write(fb.AIRSPACE_FEED, [{"w": 1000.5 + t, "tick": {"read": 2, "errors": 0}} for t in range(20)])
        alert = {"type": "alert", "id": 1, "kind": "drone", "drone_ids": [120, 121], "level": "warning"}
        write(fb.AIRSPACE_LOG, [] if alert_at is None else [
            {**alert, "ts": 1000.0 + alert_at, "state": "active"},
            {"ts": 1000.0 + alert_at, "type": "resolution", "id": 7, "drone_id": 121,
             "kind": "altitude", "state": "proposed"},
            *([] if cleared_at is None else [{**alert, "ts": 1000.0 + cleared_at, "state": "cleared"}])])
        with gzip.open(os.path.join(tmp, "truth_50hz.csv.gz"), "wt") as f:
            f.write("t,vehicle,north,east,down\n")
            for k in range(1001):
                t = k / 50
                for i, side in enumerate((-1, 1)):
                    f.write(f"{t:.4f},{i},0,{side * (100 - 10 * t):.3f},-40\n")
        return fb.analyse(argparse.Namespace(truth_hz=50.0, contact=1.0, pz_h=30.0, pz_v=15.0, alerts="",
                                             drone_map="", lookahead=self.lookahead, alert_margin=0.0), tmp)

    lookahead = 30.0
    AIR = {"source_sha256": "0" * 12, "tick_s": 1.0, "lookahead_s": 30.0, "pz_h_m": 30.0,
           "pz_v_m": 15.0, "fixes": False}

    def test_lead_time_ticks_and_fixes(self):
        with tempfile.TemporaryDirectory() as tmp:
            res = self.run_dir(tmp, self.AIR, 2.0)
        crash = next(e for e in res["alerts"]["per_event"] if e["kind"] == "midair")
        self.assertTrue(math.isclose(crash["lead_s"], 8.0, abs_tol=0.1), crash)
        self.assertEqual((res["alerts"]["missed"], res["alerts"]["false_alarms"]), (0, 0))
        air = res["airspace"]
        self.assertEqual((air["ticks"], air["ticks_all_read"], air["max_gap_s"]), (20, 20, 1.0))
        self.assertEqual([(x["drone"], x["state"], x["t"]) for x in air["resolutions"]],
                         [("B", "proposed", 2.0)])
        self.assertIn("first alert", "\n".join(fb.airspace_lines(res)))

    def test_a_silent_gateway_is_a_missed_crash(self):
        with tempfile.TemporaryDirectory() as tmp:
            res = self.run_dir(tmp, self.AIR, None)
        self.assertEqual((res["alerts"]["alerts"], res["alerts"]["missed"]), (0, 2))  # its LoS too
        self.assertIn("**missed**", "\n".join(fb.airspace_lines(res)))

    def test_an_alert_cleared_before_the_crash_is_shown_with_the_miss(self):
        self.lookahead = 5.0  # raised 9 s before it: too early for this window to count
        with tempfile.TemporaryDirectory() as tmp:
            lines = fb.airspace_lines(self.run_dir(tmp, self.AIR, 1.0, cleared_at=7.0))
        self.assertTrue(any("**missed**" in x and "no alert raised in the 5 s before it" in x for x in lines), lines)
        self.assertIn("  - alert for A-B, drone: warning t+1.0 s, cleared t+7.0 s", lines)

    def test_without_the_option_nothing_is_scored(self):
        with tempfile.TemporaryDirectory() as tmp:
            res = self.run_dir(tmp, None, 2.0)
        self.assertNotIn("alerts", res)
        self.assertNotIn("airspace", res)


if __name__ == "__main__":
    unittest.main(verbosity=1)
