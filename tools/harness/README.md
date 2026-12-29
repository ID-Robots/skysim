Conformance + scale harnesses. `conformance.py` is the acceptance gate (M2+).
M4 adds `churn.py` (spawn/despawn under load) and `scale.py` (N vehicles, tick p99 report).
Requires: ARDUPILOT_ROOT env var, `pip install pymavlink`.

## VTOL conformance (`vtol_conformance.py`, TASK-3860)

`conformance.py`'s counterpart for the quadplane, with a real `arduplane`: each round flies a
mission (vertical takeoff, transition, four waypoints, transition back, vertical landing) and a
hover over the dock followed by a QRTL, and fails on a landing over 1 m from home, 10 m of height
lost in a transition, a building contact or an ArduPilot crash, failsafe or EKF message. It writes
`results.json`, a track and the STATUSTEXTs per flight, and with `--pictures` the pilot camera's
picture in the hover, in forward flight and landing. Results: [`docs/QUADPLANE.md`](../../docs/QUADPLANE.md).

```bash
python3 tools/harness/vtol_conformance.py --rounds 3 --out build/vtol
python3 tools/harness/vtol_conformance.py --rounds 1 --tiles build/demo_map/tiles --pictures
```

## Fleet deconfliction bench (`fleet_bench.py`, TASK-3080)

N real ArduPilot SITL copters (`--model json`, one container or process each) in one skysim
world, flying AUTO waypoint missions uploaded over MAVLink, judged on skysim's ground truth
(`--truth-log` + the `midair_collisions` / `building_contacts` counters of `GET /vehicles`),
never on the EKF. Metrics live in `fleet_metrics.py` (stdlib only, tested by
`tests/fleet_metrics_test.py`).

```bash
cmake --build build --target skysim tile_cooker
python3 tools/harness/fleet_bench.py --cook-world      # OSM buildings, 3.5 km round the anchor
python3 tools/harness/fleet_bench.py --sitl-image <registry>/skyhub-sitl:dev-4ffeab5 \
    --scenario head-on --scenario dense-24 --out build/fleet_bench/run1
# later, with the gateway's AIRSPACE_BENCH_LOG (and {gateway drone_id: bench name} if needed);
# one run directory, or the whole output directory (rewrites its results.json / .md):
python3 tools/harness/fleet_bench.py --analyse build/fleet_bench/run1/dense-24 \
    --alerts airspace_bench.jsonl --drone-map drones.json
python3 tools/harness/fleet_bench.py --report build/fleet_bench/*/results.json --out docs/bench/x
```

Without `--sitl-image` it runs `$ARDUPILOT_ROOT/build/sitl/bin/arducopter`; `--sim-image`
runs skysim from an image instead of `./build/skysim`. Containers are `fleetbench-skysim` and
`fleetbench-sitl-<instance>` (native processes carry the same names as argv[0]); all are removed
at the end, also on failure or Ctrl-C, and the bench refuses to start while any `fleetbench-*`
container exists. Instances start at `--base-instance 120` (TCP 5760+10·I, UDP 9002+10·I);
busy ports fail the scenario before anything starts.

**Scenarios** (`scenarios/*.json`): `head-on`, `crossing-90`, `overtaking`, `climb-through`,
`same-pad` (both missions end in NAV_LAND on one point), `relay-pair` (20 m apart on purpose,
listed in `intended_los`), and the dense fleets `dense-8`, `dense-24`, `dense-max` (60 drones,
then `fallback_n` until one runs). The dense ones are the geometry of the BlueSky reference
(`bluesky_drone_swarm.py`): seed 7 with the same RNG calls in the same order, a 1.5 km ring
around the map anchor, heading through the centre ±20°, 300/330/360 ft AGL, 18–28 kt, 300 s.
A scenario that cannot run is reported with its reason, never skipped.

**Setup is not measured.** skysim spawns every drone on a line at the anchor (2 m apart,
westward). Each climbs to a level of its own (65 m + 2.5 m per drone), waits for the rest,
flies in GUIDED to above its start point, moves vertically onto it and waits again. Then all
switch to AUTO at once: t = 0. The window ends when every drone has finished, crashed or
disarmed, or at `timeout_s`. SITLs run at speedup 1, so the fleet moves in real time (or
slower, never faster) for a gateway watching it.

**Metrics**: LoS = closer than `--pz-h` (30 m) horizontally AND `--pz-v` (15 m) vertically,
truth sampled at `--truth-hz` (50); a pair counts once (BlueSky's `unique_los_pairs`). Mid-air
crash = a truth touch (< 1 m) confirmed by `midair_collisions` rising on both drones; building
crash = `building_contacts` rising (a wreck landing on a roof after its mid-air crash is listed
apart). Missions finished = MISSION_ITEM_REACHED of the last item (a landing: disarmed on its
pad). With `--alerts` (one JSON line per gateway alert/resolution event, `{ts, type, ...}`):
lead time = event time minus the earliest alert naming its drones within look-ahead + 10 s
before it; a false alarm is an alert with no LoS or crash of its drones in the look-ahead + 10 s
after it. Alert wall-clock `ts` is mapped to sim time through the bench's own (wall, sim) samples.

**With the gateway's airspace watching** (`--gateway-src`, `fleet_airspace.py`): the same flight, with
the gateway's real airspace code (prediction, alerts, fixes) reading every autopilot, and its alerts
scored in the same run.

```bash
mkdir gw && git -C <gateway checkout> archive <branch> | tar -x -C gw      # any source folder will do
python3 -m venv gw-venv && gw-venv/bin/pip install -r gw/requirements.txt
python3 tools/harness/fleet_bench.py --sitl-image <registry>/skyhub-sitl:dev-4ffeab5 \
    --scenario head-on --gateway-src gw --gateway-python gw-venv/bin/python --out build/fleet_bench/watched
#   --apply-fixes      also approve every fix it proposes, so the yielding drone flies it
```

`fleet_airspace.py` runs under `--gateway-python` and starts the gateway's own monitor, resolution
engine and command service on an in-memory database. The gateway talks to a drone over a rosbridge
socket; here the far end of that socket is a second MAVLink link to each SITL (SERIAL1, TCP
5762+10·I), which turns telemetry and the uploaded mission into the MAVROS topics the gateway
subscribes to, at the rates it asks for, and its service calls back into MAVLink. Everything between
is the gateway's code, unchanged and with its default thresholds: `AIRSPACE_*` variables of your
shell are not passed on. The run directory keeps `airspace.jsonl` (the `AIRSPACE_BENCH_LOG` lines)
and `airspace_feed.jsonl` (what the gateway was given, and each tick), which
`fleet_airspace.py --replay` plays again without a simulator.

*Why this way.* Its pure prediction modules alone would have been less to start, but alert levels,
their hysteresis and the fixes live in the monitor and the engine, which need the database: calling
only the pure part means rewriting the rest here, and then the bench tests the copy. A gateway in
containers needs a database server, an account and a ROS bridge per drone, and adds nothing the
airspace code reads. An in-memory database is what the gateway's own tests of this code use.
`tests/fleet_airspace_test.py` plays a recorded head-on flight through a stub gateway, and through
the real one when `FLEETBENCH_GATEWAY_SRC` and `FLEETBENCH_GATEWAY_PYTHON` name it.

*What it does not cover.* No radio or VPN delay, and no real MAVROS. The gateway starts watching when
every drone is on its start point (the climb-out is 2 m apart). Missions are uploaded straight to the
autopilots, so the check the gateway makes before a mission starts is not exercised, and of two equal
drones the one with the higher instance number yields. An approval takes no time, an operator does.
Drones that are close on purpose (`relay-pair`) are strangers to the gateway: its alerts about them
count as false alarms. With `--apply-fixes` an alert whose conflict was removed has no event after
it and counts as a false alarm too: judge false alarms on the alerts-only run.
An alert raised earlier than look-ahead + 10 s before a crash does not count for it, even when it was
active in between; the report prints every alert's steps, so a miss can be read against them.

**World**: `--cook-world` fetches OpenStreetMap buildings (Overpass) and cooks them with
`tools/cooker`, leaving out one outline: the stadium at the anchor (OSM relation 15441588). The cooker
extrudes outer rings only, so the stadium became a solid 8 m box over the pitch, and skysim's
spawn point (the anchor) is on the pitch, inside it.
