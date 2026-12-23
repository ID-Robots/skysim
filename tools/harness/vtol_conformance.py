#!/usr/bin/env python3
"""VTOL conformance (TASK-3860): fly a real ArduPlane quadplane SITL against skysim.

conformance.py's counterpart for `--frame quadplane`. Every round is two flights:

  mission  arm -> AUTO: vertical takeoff to 55 m -> transition -> 4 waypoints -> transition back
           -> vertical landing at home (NAV_VTOL_LAND) -> disarm
  qrtl     arm -> QLOITER: climb and hover over the dock -> AUTO: transition, first waypoint
           -> QRTL: transition back, vertical landing at home -> disarm

Judged on skysim's own position (GET /vehicles), never on the EKF: height lost in each transition,
landing distance from home, no building contact; and on ArduPilot's STATUSTEXT (no crash, failsafe
or EKF error). Exit code 0 iff every round passes.

Strict mode is lockstep, so the SITL's --speedup sets how fast the world runs and changes nothing
in the physics: a round is 5.5 minutes of flight, under two of ours. Times are sim seconds.

Usage (ARDUPILOT_ROOT: a checkout with a built arduplane, or a copy of a SITL image's):
  python3 tools/harness/vtol_conformance.py --rounds 3 --out build/vtol [--tiles DIR] [--pictures]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

from pymavlink import mavutil

from conformance import FAILURE_RE, Vehicle, launch_sitl, stop, wait_ready

MISSION_ALT_M = 55.0
HOVER_ALT_M = 12.0
HOVER_S = 20.0
# North, east of home. The last leg runs up to home from the south, 200 m long.
WAYPOINTS_NE = [(350.0, 0.0), (350.0, 300.0), (-200.0, 300.0), (-200.0, 0.0)]
MAX_HEIGHT_LOSS_M = 10.0
MAX_LANDING_ERROR_M = 1.0
AUTO, QLOITER, QRTL = 10, 19, 21  # ArduPlane/mode.h Mode::Number
VTOL_STATES = {0: "-", 1: "to-forward", 2: "to-hover", 3: "hover", 4: "forward"}  # MAV_VTOL_STATE
M_PER_DEG = 1.0 / 8.983204953368922e-6  # ArduPilot's flat earth, docs/PROTOCOL.md

mav = mavutil.mavlink


class Track:
    """skysim's truth for one vehicle, sampled off the control plane, with what ArduPilot says it is
    doing at that moment (the caller sets `state` and `mode`)."""

    def __init__(self, url: str) -> None:
        self.url = url
        self.rows: list[tuple] = []  # sim s, north, east, height, vtol state, airspeed
        self.last: dict = {}
        self.state = 0
        self.airspeed = 0.0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def get(self, path: str):
        with urllib.request.urlopen(self.url + path, timeout=5) as r:
            return json.load(r)

    def read(self) -> dict:
        return {"t": self.get("/metrics")["sim_time_s"], **self.get("/vehicles")[0]}

    def _run(self) -> None:
        while not self._stop.wait(0.02):
            try:
                self.last = self.read()
            except (OSError, IndexError, ValueError):
                continue
            n, e, d = self.last["pos_ned"]
            self.rows.append((self.last["t"], n, e, -d, self.state, self.airspeed))

    def close(self) -> None:
        self._stop.set()
        self._thread.join()


class Pilot:
    def __init__(self, v: Vehicle, track: Track, home: tuple[float, float]) -> None:
        self.v, self.m, self.track, self.home = v, v.mav, track, home
        self.throttle = 0  # RC override on channel 3, us; 0 = released

    def poll(self) -> None:
        """One message, and what it says of the flight written beside the truth."""
        self.m.mav.rc_channels_override_send(self.m.target_system, self.m.target_component,
                                             *[self.throttle if ch == 3 else 0 for ch in range(1, 9)])
        msg = self.v.poll(["EXTENDED_SYS_STATE", "VFR_HUD"], timeout=0.2)
        if msg is None:
            return
        if msg.get_type() == "VFR_HUD":
            self.track.airspeed = msg.airspeed
        else:
            self.track.state = msg.vtol_state

    def until(self, pred, timeout: float, what: str) -> None:
        deadline = time.time() + timeout
        while not pred():
            if self.track.last["building_contacts"]:
                n, e, d = self.track.last["pos_ned"]
                raise RuntimeError(f"hit a building, {n:.0f} m north {e:.0f} m east {-d:.0f} m up")
            if time.time() > deadline:
                raise TimeoutError(f"timeout waiting for {what}")
            self.poll()

    def armed(self) -> bool:
        return self.m.motors_armed() != 0

    def height(self) -> float:
        return -self.track.last["pos_ned"][2]

    def said(self, text: str, since: int) -> bool:
        return any(text in s for s in self.v.statustexts[since:])

    def mode(self, number: int) -> None:
        self.m.set_mode(number)
        self.until(lambda: self.m.messages["HEARTBEAT"].custom_mode == number, 20, f"mode {number}")

    def arm(self) -> None:
        for _ in range(5):
            self.m.arducopter_arm()
            try:
                self.until(self.armed, 10, "arming")
                return
            except TimeoutError:
                pass
        raise TimeoutError("did not arm")

    def gimbal(self, pitch_deg: float) -> None:
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mav.MAV_CMD_DO_MOUNT_CONTROL, 0, pitch_deg, 0, 0, 0, 0, 0,
                                     mav.MAV_MOUNT_MODE_MAVLINK_TARGETING)

    def upload(self) -> None:
        """Home, vertical takeoff, the waypoints, vertical landing at home."""
        lat0, lon0 = self.home
        items = [(mav.MAV_CMD_NAV_WAYPOINT, 0.0, 0.0, 0.0),
                 (mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0.0, 0.0, MISSION_ALT_M)]
        items += [(mav.MAV_CMD_NAV_WAYPOINT, n, e, MISSION_ALT_M) for n, e in WAYPOINTS_NE]
        items += [(mav.MAV_CMD_NAV_VTOL_LAND, 0.0, 0.0, 0.0)]
        m = self.m
        m.mav.mission_count_send(m.target_system, m.target_component, len(items))
        while True:
            msg = m.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
                               blocking=True, timeout=10)
            if msg is None:
                raise TimeoutError("mission upload stalled")
            if msg.get_type() == "MISSION_ACK":
                if msg.type != mav.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"mission refused: {msg.type}")
                return
            cmd, n, e, alt = items[msg.seq]
            lat = lat0 + n / M_PER_DEG
            lon = lon0 + e / M_PER_DEG / math.cos(math.radians(lat0 + 0.5 * n / M_PER_DEG))
            m.mav.mission_item_int_send(m.target_system, m.target_component, msg.seq,
                                        mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1, 0, 0, 0, 0,
                                        round(lat * 1e7), round(lon * 1e7), alt)


def height_loss(rows: list[tuple], state: int, settle_s: float) -> dict | None:
    """The lowest the vehicle went below where a transition (its first stretch in `state`) began,
    until `settle_s` after the state was left."""
    first = next((i for i, r in enumerate(rows) if r[4] == state), None)
    if first is None:
        return None
    end = next((i for i in range(first, len(rows)) if rows[i][4] != state), len(rows) - 1)
    window = [r for r in rows[first:] if r[0] <= rows[end][0] + settle_s]
    return {"from_m": round(rows[first][3], 2), "lowest_m": round(min(r[3] for r in window), 2),
            "loss_m": round(max(0.0, rows[first][3] - min(r[3] for r in window)), 2),
            "seconds": round(rows[end][0] - rows[first][0], 1)}


def summarise(name: str, rows: list[tuple], home: dict, end: dict) -> dict:
    hn, he, _ = home["pos_ned"]
    n, e, _ = end["pos_ned"]
    forward = [r for r in rows if r[4] == 4]
    return {
        "flight": name,
        "seconds": round(end["t"] - home["t"], 1),
        "max_height_m": round(max(r[3] for r in rows), 2),
        "to_forward": height_loss(rows, 1, settle_s=10.0),
        # The descent to land follows the transition back at once: no settling time to add.
        "to_hover": height_loss(rows, 2, settle_s=0.0),
        "cruise_airspeed_mps": [round(min(r[5] for r in forward), 1), round(max(r[5] for r in forward), 1)],
        "cruise_height_m": [round(min(r[3] for r in forward), 1), round(max(r[3] for r in forward), 1)],
        "landing_error_m": round(math.hypot(n - hn, e - he), 3),
        "building_contacts": end["building_contacts"],
    }


def fly(p: Pilot, name: str, shoot) -> dict:
    home = p.track.read()
    said = len(p.v.statustexts)
    p.upload()
    row0 = len(p.track.rows)
    if name == "mission":
        p.gimbal(-30.0)
        p.mode(AUTO)
        p.arm()
        p.until(lambda: p.track.state == 4, 120, "forward flight")
        p.until(lambda: p.said("Reached waypoint #4", said), 180, "waypoints")
        shoot("forward_flight")
        p.gimbal(-90.0)
        p.until(lambda: p.track.state in (2, 3), 180, "transition back")
        p.until(lambda: p.height() < 6.0, 180, "descent over the dock")
        shoot("landing")
    else:
        p.gimbal(-90.0)
        p.mode(QLOITER)
        p.arm()
        p.throttle = 1700
        p.until(lambda: p.height() > HOVER_ALT_M, 60, "climb")
        p.throttle = 1500  # stick centred: hold height and position
        hover_end = p.track.last["t"] + HOVER_S
        p.until(lambda: p.track.last["t"] > hover_end, 60, "hover")
        shoot("hover")
        p.m.mav.mission_set_current_send(p.m.target_system, p.m.target_component, 2)
        p.mode(AUTO)
        p.throttle = 0
        p.until(lambda: p.track.state == 4, 120, "forward flight")
        p.until(lambda: p.said("Reached waypoint #2", said), 180, "first waypoint")
        p.mode(QRTL)
        p.until(lambda: p.track.state in (2, 3), 180, "transition back")
    p.until(lambda: not p.armed(), 240, "landing and disarm")
    time.sleep(1.0)
    return summarise(name, p.track.rows[row0:], home, p.track.read())


def faults(flight: dict) -> list[str]:
    out = []
    for key in ("to_forward", "to_hover"):
        if flight[key] is None:
            out.append(f"no {key} transition seen")
        elif flight[key]["loss_m"] > MAX_HEIGHT_LOSS_M:
            out.append(f"{key}: {flight[key]['loss_m']} m of height lost")
    if flight["landing_error_m"] > MAX_LANDING_ERROR_M:
        out.append(f"landed {flight['landing_error_m']} m from home")
    if flight["building_contacts"]:
        out.append("touched a building")
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary",
                    default=os.path.expandvars("$ARDUPILOT_ROOT/build/sitl/bin/arduplane"))
    ap.add_argument("--sim", default="./build/skysim")
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--speedup", type=float, default=10.0,
                    help="how fast the SITL may run; lockstep reaches about 4")
    ap.add_argument("--instance", type=int, default=2)
    ap.add_argument("--api-port", type=int, default=18690)
    ap.add_argument("--home", default="42.1403890,24.7645490,164,0")
    ap.add_argument("--tiles", default="")
    ap.add_argument("--sim-args", default="", help="more skysim flags, e.g. '--wind 5,2,0 --gust 1,2'")
    ap.add_argument("--time-mode", default="strict", choices=["strict", "interactive"])
    ap.add_argument("--out", default="build/vtol", help="directory for the logs and pictures")
    ap.add_argument("--pictures", action="store_true",
                    help="keep the pilot camera's picture in the hover, in forward flight, landing")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    here = os.path.dirname(os.path.abspath(__file__))
    defaults = ",".join([
        os.path.expandvars("$ARDUPILOT_ROOT/Tools/autotest/default_params/quadplane.parm"),
        os.path.join(here, "params", "quadplane.parm"),
    ])
    sim_cmd = [args.sim, "--vehicles", "1", "--frame", "quadplane", "--base-instance", str(args.instance),
               "--time-mode", args.time_mode, "--dt", "0.00125", "--strict-timeout", "60",
               "--spawn-home", args.home, "--api-port", str(args.api_port), "--rangefinder",
               "--rtsp-port", "0"]
    if args.tiles:
        sim_cmd += ["--tiles", args.tiles]
    if args.pictures:
        sim_cmd += ["--camera-fps", "5", "--camera-size", "1920x1080", "--camera-fov", "81",
                    "--camera-threads", "2"]
    sim_cmd += args.sim_args.split()
    url = f"http://127.0.0.1:{args.api_port}"

    results: list[dict] = []
    failed = False
    for round_no in range(1, args.rounds + 1):
        print(f"round {round_no}")
        with open(os.path.join(args.out, f"skysim_{round_no}.log"), "w") as log:
            sim = subprocess.Popen(sim_cmd, stdout=log, stderr=subprocess.STDOUT)
        v = track = None

        def shoot(what: str) -> None:
            if args.pictures:
                req = f"{url}/instances/{args.instance}/camera.jpg"
                jpeg, drawn = b"", 0
                for _ in range(20):
                    try:
                        with urllib.request.urlopen(req, timeout=20) as r:
                            jpeg, drawn = r.read(), drawn + 1
                    except urllib.error.HTTPError as e:
                        if e.code != 404:  # 404: its first frame is still being drawn
                            raise
                    if drawn == 2:  # the first may be the last one drawn before this
                        break
                    time.sleep(0.3)
                with open(os.path.join(args.out, f"{what}_{round_no}.jpg"), "wb") as f:
                    f.write(jpeg)
                n, e, d = track.last["pos_ned"]
                heading = math.degrees(v.mav.messages["ATTITUDE"].yaw) % 360.0
                print(f"  picture {what}: {n:.1f} m north, {e:.1f} m east, {-d:.1f} m up, "
                      f"heading {heading:.1f}, airspeed {track.airspeed:.1f} m/s")

        try:
            time.sleep(1.0)
            v = Vehicle(args.instance, launch_sitl(args.binary, args.instance, args.home, defaults,
                                                   ("--speedup", str(args.speedup))))
            wait_ready(v)
            track = Track(url)
            track.last = track.read()
            v.mav.mav.command_long_send(v.mav.target_system, v.mav.target_component,
                                        mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                        mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 100000, 0, 0, 0, 0, 0)
            lat, lon = (float(x) for x in args.home.split(",")[:2])
            pilot = Pilot(v, track, (lat, lon))
            for name in ("mission", "qrtl"):
                said = len(v.statustexts)
                flight = {"round": round_no, **fly(pilot, name, shoot)}
                flight["faults"] = faults(flight) + [
                    t for t in v.statustexts[said:] if FAILURE_RE.search(t) and not re.match("GCS", t)]
                results.append(flight)
                failed = failed or bool(flight["faults"])
                print(json.dumps(flight))
        except Exception as e:  # noqa: BLE001 — report the round, fail the run
            print(f"FAIL round {round_no}: {type(e).__name__}: {e}")
            failed = True
        finally:
            stop(sim)  # before the SITL, as conformance.py does
            if v is not None:
                stop(v.proc)
                with open(os.path.join(args.out, f"statustext_{round_no}.log"), "w") as f:
                    f.write("\n".join(v.statustexts) + "\n")
            if track is not None:
                track.close()
                with open(os.path.join(args.out, f"track_{round_no}.csv"), "w") as f:
                    f.write("sim_s,north_m,east_m,height_m,vtol_state,airspeed_mps\n")
                    for r in track.rows:
                        f.write(f"{r[0]:.2f},{r[1]:.3f},{r[2]:.3f},{r[3]:.3f},"
                                f"{VTOL_STATES.get(r[4], r[4])},{r[5]:.2f}\n")
    with open(os.path.join(args.out, "results.json"), "w") as f:
        json.dump(results, f, indent=1)
    print("FAIL" if failed else f"PASS: {args.rounds} round(s), {len(results)} flights")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
