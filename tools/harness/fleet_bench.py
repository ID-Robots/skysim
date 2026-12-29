#!/usr/bin/env python3
"""Fleet deconfliction bench (TASK-3080): real ArduPilot SITL fleets in one skysim world.

Per scenario: start skysim (strict lockstep, the city tiles, a truth log) and one arducopter
SITL per drone (--model json, as crash_demo.py does), upload each drone's AUTO waypoint
mission over MAVLink, fly every drone to its start point, start all missions at once and
judge the flight on skysim's ground truth, never on the EKF: crashes (mid-air pairs,
building contacts), loss-of-separation pairs (30 m horizontal AND 15 m vertical by default),
minimum separation and missions finished; with --alerts, alert lead time and false alarms
(fleet_metrics.py). With --gateway-src the gateway's own airspace code watches the flight
(fleet_airspace.py) and its alerts are scored in the same run; --apply-fixes also flies the
fixes it proposes.

Setup, not measured: skysim spawns its vehicles on a line at the map anchor (2 m apart,
westward), so each drone climbs to its own transit altitude (65 m + 2.5 m per drone, every
drone on its own level), waits for the others, flies in GUIDED to above its start point,
moves vertically onto it and waits again. Then every drone switches to AUTO at once: that
instant is t = 0 of the measured window, which ends when every drone has finished its
mission, crashed or disarmed, or at the scenario's timeout.

Scenarios: tools/harness/scenarios/*.json (README.md, "Fleet deconfliction bench").
Every container and process started here is named fleetbench-*; all of them are removed at
the end, also on failure or Ctrl-C.

Usage:
  python3 tools/harness/fleet_bench.py --sitl-image skyhub-sitl:dev-4ffeab5 \\
      --scenario head-on --scenario dense-24 --out build/fleet_bench/run1
  python3 tools/harness/fleet_bench.py --sitl-image skyhub-sitl:dev-4ffeab5 --scenario head-on \\
      --gateway-src <gateway source> --gateway-python <its venv>/bin/python [--apply-fixes]
  python3 tools/harness/fleet_bench.py --analyse build/fleet_bench/run1/head-on --alerts gw.jsonl
  python3 tools/harness/fleet_bench.py --report build/fleet_bench/*/results.json --out docs/bench/x
"""
from __future__ import annotations

import argparse
import datetime as dt
import glob
import gzip
import json
import math
import os
import platform
import random
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from dataclasses import dataclass, field

from pymavlink import mavutil

import fleet_metrics as fm  # same-dir import
from collision_demo import arm_guided, goto
from conformance import Vehicle, stop, wait_ready

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
SCENARIO_DIR = os.path.join(HERE, "scenarios")

# skysim's default --spawn-home: the anchor the city tiles are cooked about, and every SITL's
# --home, so an autopilot's GPS is skysim's world position.
ANCHOR_LAT, ANCHOR_LON = 42.1403890, 24.7645490
HOME = f"{ANCHOR_LAT:.7f},{ANCHOR_LON:.7f},0,0"
ARDU_SCALE_INV = 89.83204953368922  # 1e-7 deg per metre (Location::offset; src/core/geo.h)
FT, KT = 0.3048, 0.514444

SITL_BIN_IN_IMAGE = "/ardupilot/build/sitl/bin/arducopter"
SITL_PARM_IN_IMAGE = "/ardupilot/Tools/autotest/default_params/copter.parm"
SKYSIM_IN_IMAGE = "/usr/local/bin/skysim"
PREFIX = "fleetbench"

COPTER_AUTO, COPTER_GUIDED = 3, 4
SPAWN_SPACING_M = -2.0      # skysim --spacing: westward; every column to 140 m west is clear
#                             of buildings (POST /mission/check, 1 m clearance): 71 drones
TRANSIT_BASE_M = 65.0       # above every building within 1.6 km of the anchor (54 m)
TRANSIT_STEP_M = 2.5
TRANSIT_CLEAR_M = 5.0       # lowest transit level above the highest start point
DESCENT_NEAR_M = 20.0       # start points closer than this take their vertical move in turn
TRANSIT_SPEED_MPS = 15.0
SETTLE_S = 3.0

AIRSPACE_LOG, AIRSPACE_FEED = "airspace.jsonl", "airspace_feed.jsonl"  # in the run directory
WATCH_WALL_S = 120.0        # for the gateway's airspace code to have read every drone


# --- geometry ---------------------------------------------------------------------------------

def ned_to_latlon(north: float, east: float) -> tuple[float, float]:
    """ArduPilot's flat-earth offset from the anchor, exactly as skysim and the SITL use it."""
    dlat = north * ARDU_SCALE_INV * 1e-7
    scale = max(math.cos(math.radians(ANCHOR_LAT + dlat * 0.5)), 0.01)
    return ANCHOR_LAT + dlat, ANCHOR_LON + east * ARDU_SCALE_INV * 1e-7 / scale


@dataclass
class DronePlan:
    name: str
    route: list[tuple[float, float, float]]  # [north, east, alt above ground]; [0] = start
    speed_mps: float
    hold_s: float = 0.0   # hover at the start point this long before the first leg
    land: bool = False    # NAV_LAND at the last point


def bluesky_ring(n: int, seed: int, ring_m: float, jitter_deg: float, alt_ft: list[float],
                 speed_kt: list[float], duration_s: float) -> list[DronePlan]:
    """The dense fleet of bluesky_drone_swarm.py scenario(): the same RNG calls in the same
    order, so drone i here is aircraft OBS<i> there. It flies its heading for duration_s."""
    rnd = random.Random(seed)
    plans = []
    for i in range(n):
        brg = rnd.uniform(0, 360)
        hdg = (brg + 180 + rnd.uniform(-jitter_deg, jitter_deg)) % 360
        alt = rnd.choice(alt_ft) * FT
        spd = rnd.uniform(speed_kt[0], speed_kt[1]) * KT
        n0 = ring_m * math.cos(math.radians(brg))
        e0 = ring_m * math.sin(math.radians(brg))
        dist = spd * duration_s
        n1 = n0 + dist * math.cos(math.radians(hdg))
        e1 = e0 + dist * math.sin(math.radians(hdg))
        plans.append(DronePlan(f"OBS{i:02d}", [(n0, e0, alt), (n1, e1, alt)], spd))
    return plans


def load_scenario(ref: str) -> dict:
    path = ref if ref.endswith(".json") else os.path.join(SCENARIO_DIR, ref + ".json")
    with open(path) as f:
        sc = json.load(f)
    sc.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    return sc


def expand(sc: dict, n: int | None = None) -> list[DronePlan]:
    if sc.get("generator") == "bluesky_ring":
        return bluesky_ring(n or sc["n"], sc["seed"], sc["ring_m"], sc["heading_jitter_deg"],
                            sc["alt_ft"], sc["speed_kt"], sc["duration_s"])
    off_n, off_e = sc.get("origin_ned", [0.0, 0.0])
    return [DronePlan(d["name"], [(p[0] + off_n, p[1] + off_e, p[2]) for p in d["route"]],
                      d["speed_mps"], d.get("hold_s", 0.0), d.get("land", False))
            for d in sc["drones"]]


def mission_items(plan: DronePlan) -> list[tuple]:
    """(frame, command, p1, p2, p3, p4, lat, lon, alt) per item; item 0 is the home slot."""
    mav = mavutil.mavlink
    rel = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    items = [(mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0,
              ANCHOR_LAT, ANCHOR_LON, 0.0),
             (mav.MAV_FRAME_MISSION, mav.MAV_CMD_DO_CHANGE_SPEED, 1, plan.speed_mps, -1, 0,
              0.0, 0.0, 0.0)]
    for k, (north, east, alt) in enumerate(plan.route):
        lat, lon = ned_to_latlon(north, east)
        items.append((rel, mav.MAV_CMD_NAV_WAYPOINT, plan.hold_s if k == 0 else 0, 0, 0, 0,
                      lat, lon, alt))
    if plan.land:
        lat, lon = ned_to_latlon(plan.route[-1][0], plan.route[-1][1])
        items.append((rel, mav.MAV_CMD_NAV_LAND, 0, 0, 0, 0, lat, lon, 0.0))
    return items


# --- processes --------------------------------------------------------------------------------

def sh(cmd: list[str], timeout: float = 60) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)


def leftover_containers() -> list[str]:
    if shutil.which("docker") is None:  # a native run needs no docker
        return []
    out = sh(["docker", "ps", "-a", "--filter", f"name=^{PREFIX}-", "--format", "{{.Names}}"])
    return [n for n in out.stdout.split() if n.startswith(PREFIX + "-")]


def image_id(image: str) -> str:
    out = sh(["docker", "image", "inspect", image, "--format", "{{.Id}}"])
    if out.returncode != 0:
        raise SystemExit(f"fleet_bench: docker image {image} not found")
    return out.stdout.strip()


def short_image(image: str) -> str:
    """The image name without its registry: artifacts name images, not hosts."""
    return image.rsplit("/", 1)[-1]


def bound_ports() -> tuple[set[int], set[int]]:
    """(TCP ports someone listens on, UDP ports someone bound), from /proc/net: no probing,
    so a foreign SITL waiting for its first GCS connection is left alone."""
    tcp: set[int] = set()
    udp: set[int] = set()
    for path, out, listen_only in (("/proc/net/tcp", tcp, True), ("/proc/net/tcp6", tcp, True),
                                   ("/proc/net/udp", udp, False), ("/proc/net/udp6", udp, False)):
        try:
            with open(path) as f:
                rows = f.read().splitlines()[1:]
        except OSError:
            continue
        for row in rows:
            cols = row.split()
            if listen_only and cols[3] != "0A":  # TCP_LISTEN
                continue
            out.add(int(cols[1].rsplit(":", 1)[1], 16))
    return tcp, udp


def busy_ports(base: int, n: int, api_port: int | None) -> list[str]:
    tcp, udp = bound_ports()
    busy = [f"tcp {api_port}"] if api_port in tcp else []
    for i in range(base, base + n):
        busy += [f"tcp {p}" for p in (5760 + 10 * i, 5762 + 10 * i, 5763 + 10 * i) if p in tcp]
        busy += [f"udp {p}" for p in (9002 + 10 * i, 5501 + 10 * i) if p in udp]
    return busy


class Procs:
    """Starts skysim and the SITLs, named fleetbench-*; kill_all() is idempotent."""

    def __init__(self, args: argparse.Namespace, run_dir: str):
        self.args, self.run_dir = args, run_dir
        self.procs: list[subprocess.Popen] = []
        self.containers: list[str] = []
        self.logs: list = []
        self.tmpdirs: list[str] = []  # native SITL working dirs (eeprom.bin)

    def _log(self, name: str):
        f = open(os.path.join(self.run_dir, f"{name}.log"), "w")
        self.logs.append(f)
        return f

    def _popen(self, cmd: list[str], name: str, **kw) -> subprocess.Popen:
        log = self._log(name)
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, **kw)
        self.procs.append(p)
        return p

    def skysim(self, n: int, truth: str) -> subprocess.Popen:
        a = self.args
        sim_args = ["--vehicles", str(n), "--base-instance", str(a.base_instance),
                    "--time-mode", "strict", "--dt", "0.00125", "--strict-timeout",
                    str(a.strict_timeout), "--spacing", str(SPAWN_SPACING_M),
                    "--api-port", str(a.api_port), "--api-bind", "127.0.0.1",
                    "--spawn-home", HOME, "--stream-radius", "600", "--stream-max", "1024"]
        name = f"{PREFIX}-skysim"
        if a.sim_image:
            self.containers.append(name)
            mounts = ["-v", f"{self.run_dir}:/fleetbench/run"]
            sim_args += ["--truth-log", "/fleetbench/run/" + os.path.basename(truth)]
            if a.tiles:
                mounts += ["-v", f"{os.path.abspath(a.tiles)}:/fleetbench/tiles:ro"]
                sim_args += ["--tiles", "/fleetbench/tiles"]
            cmd = ["docker", "run", "--rm", "--init", "--name", name, "--network", "host",
                   "--user", f"{os.getuid()}:{os.getgid()}", *mounts,
                   "--entrypoint", SKYSIM_IN_IMAGE, a.sim_image, *sim_args]
            return self._popen(cmd, name)
        sim_args += ["--truth-log", truth]
        if a.tiles:
            sim_args += ["--tiles", a.tiles]
        return self._popen([name, *sim_args], name, executable=os.path.abspath(a.sim))

    def sitl(self, instance: int) -> subprocess.Popen:
        a = self.args
        name = f"{PREFIX}-sitl-{instance}"
        sitl_args = ["--model", "json:127.0.0.1", "-I", str(instance), "--home", HOME]
        if a.sitl_image:
            self.containers.append(name)
            cmd = ["docker", "run", "--rm", "--init", "--name", name, "--network", "host",
                   "-v", f"{os.path.join(HERE, 'params')}:/fleetbench/params:ro",
                   "--entrypoint", SITL_BIN_IN_IMAGE, a.sitl_image, *sitl_args,
                   "--defaults", f"{SITL_PARM_IN_IMAGE},/fleetbench/params/skysim.parm"]
            return self._popen(cmd, name)
        root = os.environ.get("ARDUPILOT_ROOT", "")
        defaults = ",".join([os.path.join(root, "Tools/autotest/default_params/copter.parm"),
                             os.path.join(HERE, "params", "skysim.parm")])
        cwd = tempfile.mkdtemp(prefix=f"{PREFIX}-sitl-{instance}-")  # its eeprom.bin
        self.tmpdirs.append(cwd)
        return self._popen([name, *sitl_args, "--defaults", defaults], name,
                           executable=os.path.abspath(a.binary), cwd=cwd)

    def airspace(self, instances: list[int], log: str) -> subprocess.Popen:
        """The gateway's airspace code, on a MAVLink link of its own to every autopilot."""
        a = self.args
        cmd = [a.gateway_python, os.path.join(HERE, "fleet_airspace.py"),
               "--gateway-src", a.gateway_src, "--log", log,
               "--feed", os.path.join(self.run_dir, AIRSPACE_FEED),
               "--instances", ",".join(str(i) for i in instances)]
        return self._popen(cmd + ["--apply-fixes"] * a.apply_fixes, f"{PREFIX}-airspace")

    def kill_all(self) -> None:
        # Containers in one call first: a docker client does not pass SIGTERM on to the
        # autopilot, so stopping sixty clients one by one would take ten seconds each.
        if self.containers:
            try:
                sh(["docker", "rm", "-f", *self.containers], timeout=300)
            except Exception as e:  # noqa: BLE001 — still stop the processes below
                print(f"  docker rm -f failed: {e}", flush=True)
            self.containers.clear()
        for p in reversed(self.procs):  # native: SITLs first, skysim last
            if p.poll() is None:
                try:
                    stop(p, timeout=10)
                except Exception:  # noqa: BLE001 — keep cleaning up
                    pass
        self.procs.clear()
        for f in self.logs:
            f.close()
        self.logs.clear()
        for d in self.tmpdirs:
            shutil.rmtree(d, ignore_errors=True)
        self.tmpdirs.clear()


# --- the run ----------------------------------------------------------------------------------

class Aborted(Exception):
    pass


def api(port: int, path: str):
    with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=10) as resp:
        return json.loads(resp.read().decode())


@dataclass
class FleetVehicle:
    plan: DronePlan
    instance: int
    index: int
    transit_alt: float
    v: Vehicle
    items: list[tuple] = field(default_factory=list)
    home_ned: tuple[float, float] = (0.0, 0.0)
    armed: bool = False
    mode: int = -1
    started: bool = False
    finished_t: float | None = None
    disarmed_t: float | None = None
    phase: str = "boot"
    error: str | None = None
    descend_after: list[str] = field(default_factory=list)  # descent_waits()

    @property
    def last_seq(self) -> int:
        return len(self.items) - 1


class Run:
    """Shared state: skysim truth (polled), phase gates, the go signal, failure."""

    def __init__(self, args: argparse.Namespace, fleet: list[FleetVehicle], polls_path: str):
        self.args, self.fleet = args, fleet
        self.by_instance = {fv.instance: fv for fv in fleet}
        self.lock = threading.Lock()
        self.sim_t = 0.0
        self.sim_wall = time.time()
        self.pos: dict[str, tuple[float, float, float]] = {}
        self.abort = threading.Event()
        self.go = threading.Event()
        self.homes_ready = threading.Event()
        self.stop = threading.Event()
        self.reason: str | None = None
        self.gates: dict[str, set[str]] = {}
        self.polls = open(polls_path, "w")

    def fail(self, reason: str) -> None:
        with self.lock:
            if self.reason is None:
                self.reason = reason
                print(f"  ABORT: {reason}", flush=True)
        self.abort.set()

    def poll_loop(self) -> None:
        last_counts: dict[str, list[int]] = {}
        last_line = 0.0
        while not self.stop.is_set():
            try:
                m = api(self.args.api_port, "/metrics")
                vs = api(self.args.api_port, "/vehicles")
            except Exception as e:  # noqa: BLE001 — skysim gone is a failure, judged below
                if time.time() - self.sim_wall > self.args.stall_s:
                    self.fail(f"skysim API unreachable: {e}")
                time.sleep(0.5)
                continue
            now = time.time()
            t = float(m["sim_time_s"])
            counts = {}
            with self.lock:
                if t > self.sim_t:
                    self.sim_t, self.sim_wall = t, now
                for v in vs:
                    fv = self.by_instance.get(v["instance"])
                    if fv is None:
                        continue
                    n, e, d = v["pos_ned"]
                    self.pos[fv.plan.name] = (n, e, -d)
                    counts[fv.plan.name] = [v["midair_collisions"], v["building_contacts"],
                                            v["static_contacts"]]
            if counts != last_counts or now - last_line >= 1.0:
                self.polls.write(json.dumps({"w": round(now, 3), "t": t, "c": counts}) + "\n")
                self.polls.flush()  # analyse() may read it while this thread is still in a call
                last_counts, last_line = counts, now
            if now - self.sim_wall > self.args.stall_s and not self.abort.is_set():
                self.fail(f"sim time stalled at {self.sim_t:.1f} s for {self.args.stall_s:.0f} s")
            time.sleep(self.args.poll_s)
        self.polls.close()

    def where(self, fv: FleetVehicle) -> tuple[float, float, float] | None:
        with self.lock:
            return self.pos.get(fv.plan.name)

    def pump(self, fv: FleetVehicle, timeout: float) -> None:
        msg = fv.v.poll(["HEARTBEAT", "MISSION_ITEM_REACHED"], timeout=timeout)
        if msg is None:
            return
        if msg.get_type() == "HEARTBEAT":
            if msg.get_srcComponent() != 1:
                return
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            fv.mode = msg.custom_mode
            if fv.started and fv.armed and not armed and fv.disarmed_t is None:
                fv.disarmed_t = self.sim_t
            fv.armed = armed
        elif msg.get_type() == "MISSION_ITEM_REACHED" and fv.started:
            if msg.seq == fv.last_seq and fv.finished_t is None:
                fv.finished_t = self.sim_t

    def wait_for(self, fv: FleetVehicle, pred, sim_timeout: float, what: str) -> None:
        """Pump fv's MAVLink until pred() holds; the timeout is in SIM seconds."""
        deadline = self.sim_t + sim_timeout
        while not pred():
            if self.abort.is_set():
                raise Aborted(self.reason or "aborted")
            if self.sim_t > deadline:
                raise TimeoutError(f"{what} not reached within {sim_timeout:.0f} s sim")
            self.pump(fv, 0.2)

    def at_start(self, names: list[str]) -> bool:
        with self.lock:
            done = self.gates.get("at start", set())
            return all(n in done for n in names)

    def gate(self, fv: FleetVehicle, name: str, sim_timeout: float) -> None:
        with self.lock:
            self.gates.setdefault(name, set()).add(fv.plan.name)
        fv.phase = name
        self.wait_for(fv, lambda: len(self.gates[name]) == len(self.fleet), sim_timeout,
                      f"every drone at '{name}'")


def upload_mission(r: Run, fv: FleetVehicle, timeout_s: float = 60.0) -> None:
    m = fv.v.mav
    mav = mavutil.mavlink
    m.mav.mission_count_send(m.target_system, m.target_component, len(fv.items))
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if r.abort.is_set():
            raise Aborted(r.reason or "aborted")
        msg = fv.v.poll(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], timeout=1.0)
        if msg is None:
            continue
        if msg.get_type() == "MISSION_ACK":
            if msg.type == mav.MAV_MISSION_ACCEPTED:
                return
            raise RuntimeError(f"mission upload refused (MAV_MISSION_RESULT {msg.type})")
        frame, cmd, p1, p2, p3, p4, lat, lon, alt = fv.items[msg.seq]
        m.mav.mission_item_int_send(m.target_system, m.target_component, msg.seq, frame, cmd,
                                    0, 1, p1, p2, p3, p4, int(round(lat * 1e7)),
                                    int(round(lon * 1e7)), alt)
    raise TimeoutError("mission upload timed out")


def command(fv: FleetVehicle, cmd: int, *params: float) -> None:
    m = fv.v.mav
    p = list(params) + [0.0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *p)


def fly(r: Run, fv: FleetVehicle) -> None:
    """One drone: boot, upload, climb, position, wait for go, fly the AUTO mission."""
    mav = mavutil.mavlink
    a = r.args
    try:
        # Sixty containers take a while to come up; pymavlink's own connect retries for 30 s.
        port = 5760 + 10 * fv.instance
        deadline = time.time() + a.boot_timeout
        while port not in bound_ports()[0]:
            if r.abort.is_set():
                raise Aborted(r.reason or "aborted")
            if time.time() > deadline or fv.v.proc.poll() is not None:
                raise RuntimeError(f"SITL never listened on tcp {port}")
            time.sleep(0.5)
        wait_ready(fv.v, timeout=a.boot_timeout)
        m = fv.v.mav
        m.mav.request_data_stream_send(m.target_system, m.target_component,
                                       mav.MAV_DATA_STREAM_ALL, 2, 1)
        command(fv, mav.MAV_CMD_DO_SEND_BANNER)  # "ArduCopter V..." for the report
        upload_mission(r, fv)
        r.wait_for(fv, r.homes_ready.is_set, a.gate_timeout, "spawn positions")
        r.gate(fv, "ready", a.gate_timeout)

        arm_guided(fv.v)
        command(fv, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, fv.transit_alt)
        r.wait_for(fv, lambda: (r.where(fv) or (0, 0, 0))[2] > fv.transit_alt - 1.0,
                   fv.transit_alt / 2.5 * 2 + 60, "transit altitude")
        r.gate(fv, "climbed", a.gate_timeout)

        sn, se, salt = fv.plan.route[0]
        hn, he = fv.home_ned
        command(fv, mav.MAV_CMD_DO_CHANGE_SPEED, 1, TRANSIT_SPEED_MPS, -1)
        goto(fv.v, sn - hn, se - he, -fv.transit_alt)  # LOCAL frame: origin at its spawn
        dist = math.hypot(sn - hn, se - he)

        def above_start() -> bool:
            p = r.where(fv)
            return p is not None and math.hypot(p[0] - sn, p[1] - se) < 3.0

        fv.phase = "transit"
        r.wait_for(fv, above_start, dist / TRANSIT_SPEED_MPS * 2 + 90, "above start point")
        if fv.descend_after:
            fv.phase = "waiting to descend"
            r.wait_for(fv, lambda: r.at_start(fv.descend_after), a.gate_timeout,
                       f"{', '.join(fv.descend_after)} on start point")
        goto(fv.v, sn - hn, se - he, -salt)

        def on_start() -> bool:
            p = r.where(fv)
            return (p is not None and math.hypot(p[0] - sn, p[1] - se) < 2.0
                    and abs(p[2] - salt) < 1.0)

        fv.phase = "to start"
        r.wait_for(fv, on_start, abs(fv.transit_alt - salt) / 1.0 + 90, "start point")
        r.gate(fv, "at start", a.gate_timeout)

        r.wait_for(fv, r.go.is_set, a.gate_timeout, "go")
        fv.phase = "go"
        for _ in range(5):
            m.set_mode("AUTO")
            try:
                r.wait_for(fv, lambda: fv.mode == COPTER_AUTO, 5, "AUTO mode")
                break
            except TimeoutError:
                continue
        else:
            raise RuntimeError("AUTO mode refused")
        fv.started = True
        fv.phase = "mission"
        pad = fv.plan.route[-1]
        while not r.stop.is_set():
            r.pump(fv, 0.5)
            if fv.disarmed_t is not None and fv.finished_t is None and fv.plan.land:
                p = r.where(fv)  # a landing counts when it ends disarmed on its pad
                if p is not None and math.hypot(p[0] - pad[0], p[1] - pad[1]) < 3.0 \
                        and p[2] < 1.0:
                    fv.finished_t = fv.disarmed_t
            if fv.finished_t is not None:
                fv.phase = "finished"
            elif fv.disarmed_t is not None:
                fv.phase = "disarmed"
    except Aborted:
        pass
    except Exception as e:  # noqa: BLE001 — any drone failing setup fails the run
        if not fv.started:
            r.fail(f"{fv.plan.name} (instance {fv.instance}) during {fv.phase}: {e}")
        else:
            fv.error = f"monitor error after the start: {e}"  # the drone counts unfinished
            print(f"  [{fv.plan.name}] {fv.error}", flush=True)


def transit_order(plans: list[DronePlan]) -> list[int]:
    """Plan indices from the lowest start altitude up (ties by index)."""
    return sorted(range(len(plans)), key=lambda i: (plans[i].route[0][2], i))


def transit_altitudes(plans: list[DronePlan]) -> list[float]:
    """A level per drone, lowest for the lowest start altitude (shorter final descents).
    Every level is above every start point, so a drone hovering on its start is never in
    another drone's transit or on its way down from a lower level."""
    base = max([TRANSIT_BASE_M] + [p.route[0][2] + TRANSIT_CLEAR_M for p in plans])
    alts = [0.0] * len(plans)
    for rank, i in enumerate(transit_order(plans)):
        alts[i] = base + TRANSIT_STEP_M * rank
    return alts


def descent_waits(plans: list[DronePlan]) -> list[list[str]]:
    """Per drone, the drones with a lower start (lower transit level) whose start point is
    within DESCENT_NEAR_M: it starts down only after they are on their start points, so it
    never descends onto one of them and they never descend through it."""
    rank = {i: r for r, i in enumerate(transit_order(plans))}
    waits: list[list[str]] = []
    for i, p in enumerate(plans):
        sn, se = p.route[0][0], p.route[0][1]
        waits.append([q.name for j, q in enumerate(plans)
                      if rank[j] < rank[i]
                      and math.hypot(q.route[0][0] - sn, q.route[0][1] - se) < DESCENT_NEAR_M])
    return waits


def preflight(args: argparse.Namespace, plans: list[DronePlan], alts: list[float],
              homes: dict[str, tuple[float, float]]) -> list[str]:
    """Every setup leg and mission leg swept through skysim's buildings (POST /mission/check)."""
    hits = []
    for plan, talt in zip(plans, alts):
        hn, he = homes[plan.name]
        sn, se, salt = plan.route[0]
        legs = [[hn, he, -1.0], [hn, he, -talt], [sn, se, -talt], [sn, se, -salt]]
        legs += [[n, e, -alt] for n, e, alt in plan.route[1:]]
        if plan.land:
            legs.append([plan.route[-1][0], plan.route[-1][1], -0.5])
        body = json.dumps({"waypoints_ned": legs, "clearance_m": 1.0}).encode()
        req = urllib.request.Request(f"http://127.0.0.1:{args.api_port}/mission/check", data=body,
                                     method="POST")
        with urllib.request.urlopen(req, timeout=30) as resp:
            res = json.loads(resp.read().decode())
        if not res.get("checked", True):
            hits.append(f"{plan.name}: not checked (skysim has no building geometry)")
        for h in res.get("hits", []):
            hits.append(f"{plan.name} leg {h['leg']} at {[round(x) for x in h['position_ned']]}")
    return hits


def run_scenario(args: argparse.Namespace, sc: dict, n: int | None, out_dir: str) -> dict:
    plans = expand(sc, n)
    label = sc["name"] if n is None or n == sc.get("n") else f"{sc['name']} (n={n})"
    run_dir = os.path.join(out_dir, sc["name"] if n is None or n == sc.get("n")
                           else f"{sc['name']}-{len(plans)}")
    if args.gateway_src:
        label += ", with fixes" if args.apply_fixes else ", alerts only"
    os.makedirs(run_dir, exist_ok=True)
    result: dict = {"scenario": sc["name"], "label": label, "drones": len(plans),
                    "description": sc.get("description", ""), "status": "failed"}
    ref = sc.get("bluesky_reference", {}).get(str(len(plans)))
    if ref:
        result["bluesky_reference"] = ref
    print(f"\n=== {label}: {len(plans)} drone(s) -> {run_dir}", flush=True)

    # The first block of instances from --base-instance whose ports are all free (other
    # services on the host hold single ports in the SITL range; SITL instances end at 255).
    base, busy = args.base_first, busy_ports(args.base_first, len(plans), args.api_port)
    while busy and f"tcp {args.api_port}" not in busy and base + len(plans) < 256:
        base += 1
        busy = busy_ports(base, len(plans), args.api_port)
    if busy:
        result["reason"] = f"ports in use: {', '.join(busy[:6])}"
        return result
    if base != args.base_first:
        print(f"  ports busy from instance {args.base_first}: using instances {base}.."
              f"{base + len(plans) - 1}", flush=True)
    args.base_instance = base
    truth = os.path.join(run_dir, "truth.csv")
    alts = transit_altitudes(plans)
    waits = descent_waits(plans)
    procs = Procs(args, run_dir)
    fleet: list[FleetVehicle] = []
    run: Run | None = None
    wall0 = time.time()
    try:
        sim = procs.skysim(len(plans), truth)
        deadline = time.time() + 60
        while True:
            try:
                api(args.api_port, "/metrics")
                break
            except Exception:  # noqa: BLE001 — not listening yet
                pass
            if sim.poll() is not None or time.time() > deadline:
                result["reason"] = "skysim did not start (see fleetbench-skysim.log)"
                return result
            time.sleep(0.3)

        for i, plan in enumerate(plans):
            inst = args.base_instance + i
            proc = procs.sitl(inst)
            fv = FleetVehicle(plan, inst, i, alts[i], Vehicle(inst, proc),
                              descend_after=waits[i])
            fv.items = mission_items(plan)
            fleet.append(fv)
        run = Run(args, fleet, os.path.join(run_dir, "polls.jsonl"))
        poller = threading.Thread(target=run.poll_loop, daemon=True)
        poller.start()
        threads = [threading.Thread(target=fly, args=(run, fv), daemon=True) for fv in fleet]
        for t in threads:
            t.start()

        # Strict lockstep ticks (and publishes /vehicles) once a SITL connects: then read
        # where skysim spawned each drone and sweep every planned leg through the buildings.
        homes: dict[str, tuple[float, float]] = {}
        deadline = time.time() + args.boot_timeout
        while len(homes) < len(plans):
            if run.abort.is_set() or time.time() > deadline or sim.poll() is not None:
                run.fail(run.reason or "skysim never listed every drone")
                result["reason"] = run.reason
                return result
            try:
                for v in api(args.api_port, "/vehicles"):
                    idx = v["instance"] - args.base_instance
                    homes[plans[idx].name] = (v["pos_ned"][0], v["pos_ned"][1])
            except Exception:  # noqa: BLE001 — retried until the deadline
                pass
            time.sleep(0.3)
        for fv in fleet:
            fv.home_ned = homes[fv.plan.name]
        run.homes_ready.set()
        hits = preflight(args, plans, alts, homes)
        result["preflight_building_hits"] = hits
        if hits:
            print(f"  preflight: {len(hits)} leg(s) touch buildings: {hits[:5]}", flush=True)

        # Setup: everyone on its start point (or a failure).
        last_print = 0.0
        while len(run.gates.get("at start", ())) < len(fleet):
            if run.abort.is_set():
                break
            if time.time() - wall0 > args.setup_wall_s:
                run.fail(f"setup took longer than {args.setup_wall_s:.0f} s wall")
                break
            dead = [fv.plan.name for fv in fleet if fv.v.proc.poll() is not None]
            if dead or sim.poll() is not None:
                run.fail(f"process exited: {'skysim' if sim.poll() is not None else dead}")
                break
            if time.time() - last_print > 20:
                phases: dict[str, int] = {}
                for fv in fleet:
                    phases[fv.phase] = phases.get(fv.phase, 0) + 1
                print(f"  setup sim {run.sim_t:7.1f} s wall {time.time() - wall0:6.0f} s "
                      f"{phases}", flush=True)
                last_print = time.time()
            time.sleep(0.5)
        if run.abort.is_set():
            result["reason"] = run.reason
            return result
        watch = None
        if args.gateway_src:  # it starts here: the climb-out, 2 m apart, is no part of the test
            air_log = os.path.join(run_dir, AIRSPACE_LOG)
            if os.path.exists(air_log):
                os.remove(air_log)
            watch = procs.airspace([fv.instance for fv in fleet], air_log)
            deadline = time.time() + WATCH_WALL_S
            while not os.path.exists(air_log) and not run.abort.is_set():
                if watch.poll() is not None or time.time() > deadline:
                    run.fail(f"the gateway's airspace never watched (see {PREFIX}-airspace.log)")
                time.sleep(0.2)
            if run.abort.is_set():
                result["reason"] = run.reason
                return result
        t_settle = run.sim_t + SETTLE_S
        while run.sim_t < t_settle and not run.abort.is_set():
            time.sleep(0.1)
        t0 = run.sim_t
        wall_go = time.time()
        run.go.set()
        print(f"  GO at sim {t0:.1f} s (setup took {wall_go - wall0:.0f} s wall)", flush=True)

        timeout = float(sc.get("timeout_s", sc.get("duration_s", 120) + 60))
        while run.sim_t < t0 + timeout:
            if run.abort.is_set():
                break
            if sim.poll() is not None:
                run.fail("skysim exited during the mission")
                break
            if watch is not None and watch.poll() is not None:
                run.fail("the gateway's airspace stopped during the mission")
                break
            if all(fv.finished_t is not None or fv.disarmed_t is not None for fv in fleet):
                break
            if time.time() - last_print > 20:
                done = sum(fv.finished_t is not None for fv in fleet)
                dis = sum(fv.disarmed_t is not None for fv in fleet)
                print(f"  mission t+{run.sim_t - t0:6.1f} s: {done} finished, {dis} disarmed",
                      flush=True)
                last_print = time.time()
            time.sleep(0.3)
        # Two more seconds of truth so a crash at the very end is counted on both sides.
        t_end = run.sim_t
        while run.sim_t < t_end + 2.0 and not run.abort.is_set() and sim.poll() is None:
            time.sleep(0.1)
        t_end = run.sim_t
        wall_end = time.time()
        if run.abort.is_set():
            result["reason"] = run.reason
            return result
        run.stop.set()
        for t in threads:
            t.join(timeout=5)
        poller.join(timeout=25)  # one poll is two API calls of up to 10 s each
        if poller.is_alive():
            print("  poller still busy after the run: its last sample may be missing", flush=True)
        versions = sorted({s for fv in fleet for s in fv.v.statustexts
                           if s.startswith("ArduCopter V")})
        record = {
            "scenario": sc, "n": len(plans), "base_instance": args.base_instance,
            "drones": [{"name": fv.plan.name, "instance": fv.instance, "index": fv.index,
                        "home_ned": fv.home_ned, "transit_alt_m": fv.transit_alt,
                        "route": fv.plan.route, "speed_mps": fv.plan.speed_mps,
                        "land": fv.plan.land, "finished_t": fv.finished_t,
                        "disarmed_t": fv.disarmed_t, "error": fv.error} for fv in fleet],
            "t0": t0, "t_end": t_end, "wall_setup_s": round(wall_go - wall0, 1),
            "wall_mission_s": round(wall_end - wall_go, 1),
            "autopilot": versions[0] if versions else None,
            "preflight_building_hits": hits,
        }
        if watch is not None:
            record["airspace"] = {**args.gateway, "fixes": args.apply_fixes}
        with open(os.path.join(run_dir, "run.json"), "w") as f:
            json.dump(record, f, indent=1)
    finally:
        if run is not None:
            run.stop.set()
            run.abort.set()
        procs.kill_all()
    result.update(analyse(args, run_dir, full_truth=truth))
    return result


# --- analysis ---------------------------------------------------------------------------------

def airspace_watch(rec: dict, records: list[dict], feed: list[dict], to_sim: fm.TimeMap) -> dict:
    """What the gateway's airspace did in the measured window: its ticks, so that a missed crash
    can be told from a monitor that was not looking, and what became of its alerts and fixes."""
    t0, t_end = rec["t0"], rec["t_end"]
    ticks = [(t, r["tick"]) for r in feed if "tick" in r and t0 <= (t := to_sim.sim(r["w"])) <= t_end]
    times = [t0, *(t for t, _ in ticks), t_end]
    names = {d["instance"]: d["name"] for d in rec["drones"]}

    def steps(kind: str) -> list[dict]:  # "state": an active alert's is its level
        return [{"id": r["id"], "t": round(to_sim.sim(fm.parse_ts(r["ts"])) - t0, 2),
                 "drone": "-".join(names[i] for i in r.get("drone_ids") or [r["drone_id"]]),
                 "kind": r["kind"], "state": r["level"] if r["state"] == "active" else r["state"]}
                for r in records if r.get("type") == kind]

    return {**rec["airspace"], "ticks": len(ticks),
            "ticks_all_read": sum(k["read"] == len(names) for _, k in ticks),
            "max_gap_s": round(max(b - a for a, b in zip(times, times[1:])), 2),
            "errors": max((k["errors"] for _, k in ticks), default=0),
            "alert_steps": steps("alert"), "resolutions": steps("resolution")}


def analyse(args: argparse.Namespace, run_dir: str, full_truth: str | None = None) -> dict:
    with open(os.path.join(run_dir, "run.json")) as f:
        rec = json.load(f)
    sc = rec["scenario"]
    names = {d["index"]: d["name"] for d in rec["drones"]}
    t0, t_end = rec["t0"], rec["t_end"]
    intended = {fm.pair_key(a, b) for a, b in sc.get("intended_los", [])}
    # A touch must show in the sampled truth: two drones closing at up to 30 m/s move
    # 30/hz metres between samples, so the touch radius is never smaller than that. It only
    # counts as a crash where skysim's midair counters rose too.
    live = bool(full_truth and os.path.exists(full_truth))
    dec = os.path.join(run_dir, f"truth_{int(args.truth_hz)}hz.csv.gz")
    saved = sorted(glob.glob(os.path.join(run_dir, "truth_*hz.csv.gz")))
    if not live and not os.path.exists(dec) and saved:
        dec = saved[0]  # re-analysis: the rate the run saved, whatever --truth-hz says now
    truth_hz = args.truth_hz if live else float(os.path.basename(dec)[6:-len("hz.csv.gz")])
    contact = max(args.contact, 30.0 / truth_hz)
    tracker = fm.SeparationTracker(pz_h_m=args.pz_h, pz_v_m=args.pz_v, contact_m=contact)
    first: dict[str, fm.Pos] = {}
    if live:
        with open(full_truth) as src, gzip.open(dec, "wt") as out:
            out.write("t,vehicle,north,east,down\n")
            for t, sample in fm.read_truth(src, names, args.truth_hz, t_to=t_end):
                if not first:
                    first = dict(sample)
                for d in rec["drones"]:
                    p = sample.get(d["name"])
                    if p is not None:
                        out.write(f"{t:.4f},{d['index']},{p[0]:.3f},{p[1]:.3f},{-p[2]:.3f}\n")
                if t >= t0:
                    tracker.add(t, sample)
        if not args.keep_truth:
            os.remove(full_truth)
    else:
        with fm.open_text(dec) as src:
            # Every sample of the saved file: sampling it again would drop ticks off the grid.
            for t, sample in fm.read_truth(src, names, 0.0, t_from=t0, t_to=t_end):
                tracker.add(t, sample)
    tracker.finish()

    mapping_ok = None
    if first:  # truth index i must be the drone spawned at instance base + i
        mapping_ok = all(math.hypot(first[d["name"]][0] - d["home_ned"][0],
                                    first[d["name"]][1] - d["home_ned"][1]) < 1.0
                         for d in rec["drones"] if d["name"] in first)

    mid_polls, bld_polls, walls = [], [], []
    with open(os.path.join(run_dir, "polls.jsonl")) as f:
        for line in f:
            p = json.loads(line)
            mid_polls.append((p["t"], {k: v[0] for k, v in p["c"].items()}))
            bld_polls.append((p["t"], {k: v[1] for k, v in p["c"].items()}))
            walls.append((p["w"], p["t"]))
    mid_rises = fm.counter_rises(mid_polls)
    bld_rises = fm.counter_rises(bld_polls)
    midair, building, unexplained, wrecks = fm.crash_events(tracker, mid_rises, bld_rises,
                                                            t0, t_end)
    out = fm.summarize(tracker, midair, building, unexplained, t0, intended, wrecks)
    out["status"] = "ok"
    out["setup_crashes"] = {
        "midair_vehicles": sorted(v for v, rs in mid_rises.items() if any(r[1] < t0 for r in rs)),
        "building_vehicles": sorted(v for v, rs in bld_rises.items()
                                    if any(r[1] < t0 for r in rs)),
    }
    fin = [d for d in rec["drones"] if d["finished_t"] is not None]
    out["missions"] = {"finished": len(fin), "total": len(rec["drones"]),
                       "unfinished": [d["name"] for d in rec["drones"] if d["finished_t"] is None],
                       "last_finish_t": round(max(d["finished_t"] for d in fin) - t0, 1)
                       if fin else None}
    out["sim"] = {"t0": round(t0, 2), "measured_s": round(t_end - t0, 1),
                  "wall_setup_s": rec["wall_setup_s"], "wall_mission_s": rec["wall_mission_s"],
                  "realtime_factor": round((t_end - t0) / rec["wall_mission_s"], 2)
                  if rec["wall_mission_s"] else None}
    out["truth_index_mapping_ok"] = mapping_ok
    out["errors"] = [f"{d['name']}: {d['error']}" for d in rec["drones"] if d.get("error")]
    out["autopilot"] = rec.get("autopilot")
    out["preflight_building_hits"] = rec.get("preflight_building_hits", [])
    out["params"] = {"pz_h_m": args.pz_h, "pz_v_m": args.pz_v, "truth_hz": truth_hz,
                     "contact_m": contact}
    alerts = args.alerts
    if not alerts and rec.get("airspace"):  # the run's own: the gateway watched it
        alerts = os.path.join(run_dir, AIRSPACE_LOG)
    if alerts:
        resolve = {d["name"]: d["name"] for d in rec["drones"]}
        resolve.update({str(d["instance"]): d["name"] for d in rec["drones"]})
        if args.drone_map:
            with open(args.drone_map) as f:
                resolve.update({str(k): str(v) for k, v in json.load(f).items()})
        with open(alerts) as f:
            records = fm.load_alerts(f)
        events = sorted(fm.los_events(tracker, intended) + midair + building, key=lambda e: e.t)
        out["alerts"] = fm.score_alerts(records, events, fm.TimeMap(walls), resolve,
                                        args.lookahead, t0, t_end, args.alert_margin)
        if rec.get("airspace") and not args.alerts:
            with open(os.path.join(run_dir, AIRSPACE_FEED)) as f:
                out["airspace"] = airspace_watch(rec, records, fm.load_alerts(f), fm.TimeMap(walls))
            out["airspace"]["window_s"] = args.lookahead + args.alert_margin
    with open(os.path.join(run_dir, "result.json"), "w") as f:
        json.dump(out, f, indent=1)
    return out


# --- reports ----------------------------------------------------------------------------------

def git_sha() -> str:
    """HEAD, and the last commit that changed skysim's source (src/; -dirty: local edits)."""
    head = sh(["git", "-C", REPO, "rev-parse", "--short=12", "HEAD"]).stdout.strip()
    src = sh(["git", "-C", REPO, "log", "-1", "--format=%h", "--abbrev=12", "--", "src"])
    dirty = sh(["git", "-C", REPO, "status", "--porcelain", "--", "src"]).stdout.strip()
    return f"{head} (src/ last changed in {src.stdout.strip()}{'-dirty' if dirty else ''})"


def host_info() -> dict:
    cpu = ""
    with open("/proc/cpuinfo") as f:
        for line in f:
            if line.startswith("model name"):
                cpu = line.split(":", 1)[1].strip()
                break
    mem_gb = 0.0
    with open("/proc/meminfo") as f:
        for line in f:
            if line.startswith("MemTotal"):
                mem_gb = int(line.split()[1]) / 1024 / 1024
    return {"cpu": cpu, "cores": os.cpu_count(), "ram_gb": round(mem_gb, 1),
            "kernel": platform.release(), "python": platform.python_version(),
            "loadavg_at_start": [round(x, 2) for x in os.getloadavg()]}


def airspace_lines(r: dict) -> list[str]:
    """The report's lines of a run the gateway's airspace watched."""
    air = r["airspace"]
    lines = [f"  - gateway airspace, {'every fix approved at once' if air['fixes'] else 'alerts only'}"
             f": {air['ticks']} ticks, every drone read in {air['ticks_all_read']}, longest gap "
             f"{air['max_gap_s']} s, {air['errors']} errors logged"]
    for ev in r["alerts"]["per_event"]:
        if ev["kind"] != "los":
            lead = (f"**missed**, no alert raised in the {air['window_s']:g} s before it" if ev["lead_s"] is None
                    else f"first alert {ev['lead_s']} s before it")
            lines.append(f"  - {ev['kind']} crash {'-'.join(ev['vehicles'])} at t+{ev['t']} s: {lead}")
    for what, records in (("alert", air["alert_steps"]), ("fix", air["resolutions"])):
        for i in dict.fromkeys(x["id"] for x in records):
            steps = [x for x in records if x["id"] == i]
            lines.append(f"  - {what} for {steps[0]['drone']}, {steps[0]['kind']}: "
                         + ", ".join(f"{x['state']} t+{x['t']} s" for x in steps))
    if air["fixes"]:
        lines.append("  - a conflict its fix removed leaves an alert with no event after it: the "
                     "table counts it as a false alarm; judge false alarms on the alerts-only run")
    return lines


def write_report(doc: dict, out: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out + ".json", "w") as f:
        json.dump(doc, f, indent=1)
    runs = doc["runs"]
    lines = [f"# Fleet deconfliction bench — {doc.get('title', 'results')}", ""]
    lines.append(f"Generated by `tools/harness/fleet_bench.py` on {doc['date']}. "
                 "Ground truth is skysim's (truth log + collision counters), never the EKF.")
    lines.append("")
    lines.append("| | |\n|---|---|")
    h = doc["host"]
    lines.append(f"| Host | {h['cpu']}, {h['cores']} cores, {h['ram_gb']} GB RAM, "
                 f"Linux {h['kernel']} |")
    lines.append(f"| skysim | {doc['skysim']} |")
    lines.append(f"| SITL | {doc['sitl']} |")
    lines.append(f"| World | {doc.get('world', doc.get('tiles'))} |")
    p = doc["params"]
    lines.append(f"| Separation | LoS = closer than {p['pz_h_m']:g} m horizontally AND "
                 f"{p['pz_v_m']:g} m vertically; truth sampled at {p['truth_hz']:g} Hz |")
    watched = {r["airspace"]["source_sha256"]: r["airspace"] for r in runs if r.get("airspace")}
    for a in watched.values():
        lines.append(f"| Gateway | its airspace package (sha256 {a['source_sha256']}), with its own settings: "
                     f"look-ahead {a['lookahead_s']:g} s, zone {a['pz_h_m']:g} m / {a['pz_v_m']:g} m, "
                     f"a tick every {a['tick_s']:g} s |")
    lines.append(f"| Scenarios | {', '.join(r['label'] for r in runs)} |")
    lines.append("")
    lines.append(fm.markdown_table([dict(r, scenario=r["label"]) for r in runs]))
    at = fm.alerts_table([dict(r, scenario=r["label"]) for r in runs])
    if at:
        lines += ["Alerts (gateway AIRSPACE_BENCH_LOG):", "", at]
    lines.append("Per run: a mid-air crash is a truth touch (centres closer than "
                 f"{p.get('contact_m', 1.0):g} m) confirmed by skysim's `midair_collisions` "
                 "rising on both drones (events / drones involved); a building crash is a rise of "
                 "`building_contacts`; LoS pairs count each pair once (BlueSky's "
                 "`unique_los_pairs`), the unintended ones in brackets; missions finished = "
                 "the drone reached its last mission item.")
    lines.append("")
    for r in runs:
        lines.append(f"- **{r['label']}** — {r.get('description', '')}")
        if r.get("status") != "ok":
            lines.append(f"  - did not run: {r.get('reason')}")
            continue
        s = r["sim"]
        lines.append(f"  - measured {s['measured_s']} s sim ({s['realtime_factor']}x real time), "
                     f"setup {s['wall_setup_s']:.0f} s wall")
        c = r["crashes"]
        if c["midair"]:
            lines.append("  - mid-air: " + ", ".join(
                f"{'-'.join(m['vehicles'])} at t+{m['t']} s" for m in c["midair"]))
        if c["midair_unattributed"]:
            lines.append("  - mid-air counter rose with no truth touch: " + ", ".join(
                f"{m['vehicle']} at t+{m['t']} s" for m in c["midair_unattributed"]))
        if c["building_list"]:
            lines.append("  - building: " + ", ".join(
                f"{m['vehicle']} at t+{m['t']} s" for m in c["building_list"]))
        if c.get("wreck_on_building"):
            lines.append("  - wreck came down on a building after its mid-air crash (not "
                         "counted as a building crash): " + ", ".join(
                             f"{m['vehicle']} at t+{m['t']} s" for m in c["wreck_on_building"]))
        if r.get("airspace"):
            lines += airspace_lines(r)
        su = r.get("setup_crashes", {})
        if su.get("midair_vehicles") or su.get("building_vehicles"):
            lines.append(f"  - crashes during setup (not in the table): {su}")
        for err in r.get("errors", []):
            lines.append(f"  - {err}")
        if r["missions"]["unfinished"]:
            lines.append(f"  - unfinished: {', '.join(r['missions']['unfinished'])}")
        if r.get("preflight_building_hits"):
            lines.append(f"  - preflight: {len(r['preflight_building_hits'])} planned leg(s) "
                         "cross building geometry")
        if r.get("attempts"):
            for att in r["attempts"]:
                lines.append(f"  - attempt n={att['drones']}: {att.get('reason')}")
    lines.append("")
    if doc.get("command"):
        lines += ["Command:", "", "```", doc["command"], "```", ""]
    with open(out + ".md", "w") as f:
        f.write("\n".join(lines))
    print(f"wrote {out}.md and {out}.json")


# OSM relation of the stadium at the anchor: building=stadium, an outer ring round the stands
# and an inner ring round the pitch. tools/cooker/osm_buildings.py extrudes outer rings only,
# so it becomes one solid 8 m (default height) prism over the pitch — and skysim spawns every
# drone on the pitch, inside it. The bench world leaves this one outline out.
STADIUM_RELATION = 15441588


def cook_world(tiles: str, radius_m: float) -> int:
    """OSM buildings within radius_m of the anchor, minus the stadium outline, cooked to tiles."""
    work = os.path.dirname(os.path.abspath(tiles.rstrip("/")))
    cache = os.path.join(work, f"osm_overpass_r{int(radius_m)}.json")
    objs = os.path.join(work, "obj")
    cooker = os.path.join(REPO, "tools", "cooker", "osm_buildings.py")
    common = [sys.executable, cooker, objs, "--lat", f"{ANCHOR_LAT:.7f}", "--lon",
              f"{ANCHOR_LON:.7f}", "--radius", str(radius_m), "--cache", cache]
    if not os.path.exists(cache):  # fetch once (Overpass), then cook from the cache
        subprocess.run(common, check=True, stdout=subprocess.DEVNULL)
    with open(cache) as f:
        osm = json.load(f)
    osm["elements"] = [e for e in osm["elements"]
                       if (e.get("type"), e.get("id")) != ("relation", STADIUM_RELATION)]
    with open(cache, "w") as f:
        json.dump(osm, f)
    # Only the cookers' own outputs: --tiles may point at a directory that holds other files.
    for d, pats in ((objs, ("*.obj", "anchor.json")), (tiles, ("*.jshape", "index.json"))):
        for pat in pats:
            for p in glob.glob(os.path.join(d, pat)):
                os.remove(p)
    subprocess.run(common, check=True, stdout=subprocess.DEVNULL)
    tile_cooker = os.path.join(REPO, "build", "tile_cooker")
    subprocess.run([tile_cooker, tiles, "--anchor", f"{ANCHOR_LAT:.7f},{ANCHOR_LON:.7f},0",
                    *sorted(glob.glob(os.path.join(objs, "*.obj")))], check=True,
                   stdout=subprocess.DEVNULL)
    stamp = osm.get("osm3s", {}).get("timestamp_osm_base", "?")
    print(f"cooked {len(glob.glob(os.path.join(tiles, '*.jshape')))} tiles into {tiles} "
          f"(OpenStreetMap data of {stamp}, stadium outline {STADIUM_RELATION} left out)")
    return 0


def world_info(tiles: str) -> str:
    if not tiles:
        return "no buildings"
    work = os.path.dirname(os.path.abspath(tiles.rstrip("/")))
    caches = sorted(glob.glob(os.path.join(work, "osm_overpass_r*.json")))
    if not caches:
        return f"tiles from {tiles}"
    with open(caches[0]) as f:
        osm = json.load(f)
    radius = os.path.basename(caches[0])[len("osm_overpass_r"):-len(".json")]
    return (f"OpenStreetMap buildings within {radius} m of the anchor (data of "
            f"{osm.get('osm3s', {}).get('timestamp_osm_base', '?')}), cooked by "
            f"tools/cooker; stadium outline {STADIUM_RELATION} left out "
            "(`fleet_bench.py --cook-world`)")


def public_arg(a: str, args: argparse.Namespace) -> str:
    """A command-line word fit for a committed report: images without their registry,
    paths relative to the repository or the home directory."""
    for image in (args.sitl_image, args.sim_image):
        if image:
            a = a.replace(image, short_image(image))
    if args.gateway_src:  # whole words or what is inside them: "gw" is no part of "gw-venv"
        for path, name in ((args.gateway_python, "<gateway python>"), (args.gateway_src, "<gateway source>")):
            base = path.rstrip(os.sep) or path
            flag, eq, value = a.partition("=") if a.startswith("--") else ("", "", a)
            if value in (path, base):
                value = name
            elif value.startswith(base + os.sep):
                value = name + value[len(base):]
            a = flag + eq + value
    a = a.replace(REPO + os.sep, "").replace(REPO, ".")
    return a.replace(os.path.expanduser("~"), "~")


def gateway_check(args: argparse.Namespace) -> dict:
    """Load the gateway once before anything flies: what will watch, or why it cannot."""
    out = sh([args.gateway_python, os.path.join(HERE, "fleet_airspace.py"), "--gateway-src",
              args.gateway_src, "--check"], timeout=120)
    if out.returncode != 0:
        raise SystemExit("fleet_bench: --gateway-src does not load with --gateway-python:\n"
                         + out.stderr.strip()[-1500:])
    return json.loads(out.stdout.strip().splitlines()[-1])


def scenario_refs(args: argparse.Namespace) -> list[str]:
    if args.scenario == ["all"] or not args.scenario:
        return [os.path.splitext(os.path.basename(p))[0]
                for p in sorted(glob.glob(os.path.join(SCENARIO_DIR, "*.json")))]
    return args.scenario


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--scenario", action="append", default=[],
                    help="name in tools/harness/scenarios or a .json path; repeat; 'all'")
    ap.add_argument("--sim", default="./build/skysim", help="skysim binary (native run)")
    ap.add_argument("--sim-image", default="", help="run skysim from this docker image instead")
    ap.add_argument("--tiles", default="build/fleet_world/tiles",
                    help="world tiles (--cook-world builds them; '' = no buildings)")
    ap.add_argument("--sitl-image", default="", help="docker image with arducopter at "
                    + SITL_BIN_IN_IMAGE)
    ap.add_argument("--binary", default=os.path.expandvars(
        "$ARDUPILOT_ROOT/build/sitl/bin/arducopter"), help="native arducopter (no --sitl-image)")
    ap.add_argument("--base-instance", type=int, default=120)
    ap.add_argument("--api-port", type=int, default=18700)
    ap.add_argument("--pz-h", type=float, default=30.0, help="horizontal protected zone, m")
    ap.add_argument("--pz-v", type=float, default=15.0, help="vertical protected zone, m")
    ap.add_argument("--contact", type=float, default=1.0, help="truth distance of a touch, m")
    ap.add_argument("--truth-hz", type=float, default=50.0)
    ap.add_argument("--keep-truth", action="store_true", help="keep the full-rate truth.csv")
    ap.add_argument("--alerts", default="", help="gateway AIRSPACE_BENCH_LOG jsonl")
    ap.add_argument("--drone-map", default="", help="json {gateway drone_id: bench name}")
    ap.add_argument("--gateway-src", default="", metavar="DIR",
                    help="fly with the gateway's airspace code watching and score its alerts in the "
                    "same run: a gateway source folder (a checkout, or a git archive of the branch to "
                    "test). Needs --gateway-python; no gateway, database or account has to run")
    ap.add_argument("--gateway-python", default=sys.executable, metavar="PYTHON",
                    help="a Python with the gateway's requirements.txt installed, for --gateway-src "
                    "(default: this one)")
    ap.add_argument("--apply-fixes", action="store_true",
                    help="with --gateway-src: approve every fix the gateway proposes at once, so the "
                    "yielding drone flies it (default: alerts only, no drone is commanded)")
    ap.add_argument("--lookahead", type=float, default=30.0, help="alert look-ahead, s")
    ap.add_argument("--alert-margin", type=float, default=10.0)
    ap.add_argument("--boot-timeout", type=float, default=600.0, help="wall s")
    ap.add_argument("--gate-timeout", type=float, default=900.0, help="sim s")
    ap.add_argument("--stall-s", type=float, default=120.0, help="wall s without sim progress")
    ap.add_argument("--setup-wall-s", type=float, default=3600.0, help="wall s for the setup")
    ap.add_argument("--strict-timeout", type=float, default=120.0)
    ap.add_argument("--poll-s", type=float, default=0.25)
    ap.add_argument("--n", type=int, default=0, help="override a dense scenario's drone count")
    ap.add_argument("--out", default="", help="output directory (runs) or report path stem")
    ap.add_argument("--title", default="results")
    ap.add_argument("--analyse", default="",
                    help="re-analyse a run directory, or every run of a bench output directory")
    ap.add_argument("--report", nargs="*", default=None, help="merge results.json files")
    ap.add_argument("--cook-world", action="store_true",
                    help="build the bench world into --tiles (OSM via Overpass) and exit")
    ap.add_argument("--world-radius", type=float, default=3500.0)
    args = ap.parse_args()

    if args.cook_world:
        return cook_world(args.tiles, args.world_radius)
    args.base_first = args.base_instance
    if args.report is not None:
        docs = []
        for p in args.report:
            with open(p) as f:
                docs.append(json.load(f))
        merged = dict(docs[0])
        for key in ("skysim", "sitl", "world", "date"):  # every distinct value, in order
            merged[key] = "; ".join(dict.fromkeys(str(d.get(key)) for d in docs))
        hosts = {json.dumps(d["host"], sort_keys=True) for d in docs}
        if len({(d["host"]["cpu"], d["host"]["cores"]) for d in docs}) > 1:
            print(f"fleet_bench: merging runs from {len(hosts)} different hosts; the report "
                  "names the first")
        merged["runs"] = [r for d in docs for r in d["runs"]]
        merged["command"] = "\n".join(d.get("command", "") for d in docs)
        merged["title"] = args.title
        write_report(merged, args.out or "fleet_report")
        return 0
    if args.analyse and os.path.exists(os.path.join(args.analyse, "results.json")):
        # A whole bench output: re-analyse every run that flew, rewrite results.json/.md.
        with open(os.path.join(args.analyse, "results.json")) as f:
            doc = json.load(f)
        for r in doc["runs"]:
            if r.get("status") != "ok":
                continue
            for name in (r["scenario"], f"{r['scenario']}-{r['drones']}"):
                if os.path.exists(os.path.join(args.analyse, name, "run.json")):
                    r.update(analyse(args, os.path.join(args.analyse, name)))
                    break
        doc["params"].update(pz_h_m=args.pz_h, pz_v_m=args.pz_v, lookahead_s=args.lookahead)
        flown = [r for r in doc["runs"] if r.get("status") == "ok"]
        if flown:  # as the runs were analysed: their saved truth rate and touch radius
            doc["params"].update(truth_hz=flown[0]["params"]["truth_hz"],
                                 contact_m=flown[0]["params"]["contact_m"])
        with open(os.path.join(args.analyse, "results.json"), "w") as f:
            json.dump(doc, f, indent=1)
        write_report(doc, os.path.join(args.analyse, "results"))
        return 0
    if args.analyse:
        res = analyse(args, args.analyse)
        print(json.dumps({k: res[k] for k in ("crashes", "los", "min_separation", "missions")
                          if k in res}, indent=1))
        if "alerts" in res:
            print(json.dumps({k: v for k, v in res["alerts"].items() if k != "per_event"},
                             indent=1))
        return 0

    if not args.sitl_image and not os.path.exists(args.binary):
        ap.error("give --sitl-image or a built --binary (ARDUPILOT_ROOT)")
    if not args.sitl_image and not os.environ.get("ARDUPILOT_ROOT"):
        ap.error("native SITL needs ARDUPILOT_ROOT (its copter default params)")
    if not args.sim_image and not os.path.exists(args.sim):
        ap.error(f"{args.sim} not built (cmake --build build --target skysim) and no --sim-image")
    if args.tiles and not os.path.isdir(args.tiles):
        ap.error(f"--tiles {args.tiles}: not a directory (see README, real buildings)")
    if args.apply_fixes and not args.gateway_src:
        ap.error("--apply-fixes needs --gateway-src: the fixes are the gateway's")
    if args.alerts and args.gateway_src:
        ap.error("--alerts and --gateway-src: a watched flight scores its own alerts")
    left = leftover_containers()
    if left:
        print(f"fleet_bench: {PREFIX}-* containers exist ({', '.join(left[:5])}): another "
              "bench is running or one was not cleaned up; refusing to touch them")
        return 2

    if args.gateway_src:
        args.gateway = gateway_check(args)

    def on_term(signum, frame):  # finally-blocks clean up on SIGTERM as on Ctrl-C
        raise SystemExit(128 + signum)
    signal.signal(signal.SIGTERM, on_term)

    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = os.path.abspath(args.out or os.path.join("build", "fleet_bench", stamp))
    os.makedirs(out_dir, exist_ok=True)
    doc = {
        "date": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "host": host_info(),
        "skysim": (f"image {short_image(args.sim_image)} ({image_id(args.sim_image)[:19]})"
                   if args.sim_image else f"{git_sha()}, built from this repository"),
        "sitl": (f"image {short_image(args.sitl_image)} ({image_id(args.sitl_image)[:19]})"
                 if args.sitl_image else os.path.basename(args.binary)),
        "tiles": args.tiles,
        "world": world_info(args.tiles),
        "params": {"pz_h_m": args.pz_h, "pz_v_m": args.pz_v, "truth_hz": args.truth_hz,
                   "contact_m": max(args.contact, 30.0 / args.truth_hz),
                   "lookahead_s": args.lookahead},
        "command": "python3 tools/harness/fleet_bench.py " + " ".join(
            public_arg(a, args) for a in sys.argv[1:]),
        "runs": [],
    }
    status = 0
    try:
        for ref in scenario_refs(args):
            sc = load_scenario(ref)
            if sc.get("generator"):
                tries = [args.n or sc["n"]] + ([] if args.n else sc.get("fallback_n", []))
            else:
                tries = [None]  # a fixed route list: --n does not apply
            attempts = []
            for n in tries:
                try:
                    res = run_scenario(args, sc, n, out_dir)
                except Exception as e:  # noqa: BLE001 — report it, run the next scenario
                    res = {"scenario": sc["name"], "label": sc["name"], "status": "failed",
                           "drones": len(expand(sc, n)), "reason": f"bench error: {e!r}",
                           "description": sc.get("description", "")}
                if res.get("status") == "ok" or n is None:
                    break
                attempts.append({"drones": res["drones"], "reason": res.get("reason")})
                print(f"  {sc['name']} with {n} drones did not run: {res.get('reason')}")
            if attempts:
                res["attempts"] = attempts
            doc["runs"].append(res)
            if res.get("status") != "ok":
                status = 1
            with open(os.path.join(out_dir, "results.json"), "w") as f:
                json.dump(doc, f, indent=1)
    finally:
        try:
            left = leftover_containers()
            if left:
                sh(["docker", "rm", "-f", *left], timeout=300)
        except Exception as e:  # noqa: BLE001 — the report below is still written
            print(f"fleet_bench: removing {PREFIX}-* containers failed: {e}")
    write_report(doc, os.path.join(out_dir, "results"))
    return status


if __name__ == "__main__":
    sys.exit(main())
