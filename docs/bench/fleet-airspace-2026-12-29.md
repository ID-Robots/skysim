# Fleet deconfliction bench with the gateway's airspace watching, 2026-12-29

Three of the scenarios of [the baseline](fleet-baseline-2026-12-04.md) flown again, one at a time, by
`tools/harness/fleet_bench.py --gateway-src`: once with the gateway's airspace code raising alerts
only, once with every fix it proposes approved at once (`--apply-fixes`). Crashes and separation are
skysim's ground truth. Alerts are the gateway's own lines, scored by `fleet_metrics.py`. How the
gateway's code is run, and why that way: [tools/harness/README.md](../../tools/harness/README.md).

In short, over two passes each:

- **head-on and crossing-90:** the gateway warned 17 to 18 s before each crash, with no false alarm. With
  the fix flown the drones kept 23.8 m and 146 m apart.
- **same-pad: missed.** The alert is cleared when the first drone is 1 m above the pad, and the second one
  comes down on it 13 s later. The fix delays that crash by 51 s; it does not prevent it.

| | |
|---|---|
| Host | AMD Ryzen 7 5700X 8-Core Processor, 16 cores, 62.7 GB RAM; load average before each flight 2.3 to 11.2 |
| skysim | 43999a718b0a, built from this repository |
| SITL | image skyhub-sitl:dev-4ffeab5 (sha256:c9254078d31d), as in the baseline |
| Gateway | its development branch at 604b5567 (2026-12-29), unchanged; airspace package sha256 db2ae6b0d931 |
| Its settings | its defaults: look-ahead 30 s, zone 30 m / 15 m, a tick every 1 s |
| World | OpenStreetMap buildings within 3500 m of the anchor, data of 2026-12-29 |
| Separation | LoS = closer than 30 m horizontally AND 15 m vertically; truth sampled at 50 Hz |

## Results

### head-on

| Run | Mid-air crash | LoS pairs | Closest, 3D | Missions finished (last at) | First alert before the crash | Missed crashes | Alerts / false alarms | Fix for B |
|---|---|---|---|---|---|---|---|---|
| baseline, 2026-12-04 | yes, t+19.5 s | 1 | 0.39 m | 2/2 | – | – | – | – |
| baseline, 2026-12-29 | yes, t+19.36 s | 1 | 0.37 m | 2/2 (t+39.9 s) | – | – | – | – |
| alerts only, pass 1 | yes, t+19.36 s | 1 | 0.36 m | 2/2 (t+39.6 s) | 18.37 s | 0 | 1 / 0 | altitude proposed, not approved |
| alerts only, pass 2 | yes, t+19.25 s | 1 | 0.38 m | 2/2 (t+39.6 s) | 18.22 s | 0 | 1 / 0 | altitude proposed, not approved |
| with fixes, pass 1 | no | 0 | 23.76 m | 2/2 (t+73.8 s) | no crash | 0 | 1 / 1 | altitude, t+2.1 to t+37.0 s |
| with fixes, pass 2 | no | 0 | 23.75 m | 2/2 (t+74 s) | no crash | 0 | 1 / 1 | altitude, t+2.3 to t+37.3 s |

### crossing-90

| Run | Mid-air crash | LoS pairs | Closest, 3D | Missions finished (last at) | First alert before the crash | Missed crashes | Alerts / false alarms | Fix for B |
|---|---|---|---|---|---|---|---|---|
| baseline, 2026-12-04 | yes, t+19.37 s | 1 | 0.37 m | 2/2 | – | – | – | – |
| baseline, 2026-12-29, pass 1 | no, passed without contact | 1 | 0.77 m | 2/2 (t+37.6 s) | – | – | – | – |
| baseline, 2026-12-29, pass 2 | no, passed without contact | 1 | 0.92 m | 2/2 (t+37.6 s) | – | – | – | – |
| baseline, 2026-12-29, pass 3 | no, passed without contact | 1 | 0.50 m | 2/2 (t+37.9 s) | – | – | – | – |
| baseline, 2026-12-29, bench before this change, pass 1 | no, passed without contact | 1 | 1.07 m | 2/2 (t+37.9 s) | – | – | – | – |
| baseline, 2026-12-29, bench before this change, pass 2 | yes, t+19.31 s | 1 | 0.40 m | 2/2 (t+37.9 s) | – | – | – | – |
| alerts only, pass 1 | yes, t+19.32 s | 1 | 0.39 m | 2/2 (t+37.9 s) | 17.34 s | 0 | 1 / 0 | hold proposed, not approved |
| alerts only, pass 2 | yes, t+19.3 s | 1 | 0.40 m | 1/2 (t+37.9 s) | 17.37 s | 0 | 1 / 0 | hold proposed, not approved |
| with fixes, pass 1 | no | 0 | 146.49 m | 2/2 (t+59 s) | no crash | 0 | 1 / 1 | hold, t+1.2 to t+22.2 s |
| with fixes, pass 2 | no | 0 | 146.00 m | 2/2 (t+58.7 s) | no crash | 0 | 1 / 1 | hold, t+2.2 to t+22.1 s |

### same-pad

| Run | Mid-air crash | LoS pairs | Closest, 3D | Missions finished (last at) | First alert before the crash | Missed crashes | Alerts / false alarms | Fix for B |
|---|---|---|---|---|---|---|---|---|
| baseline, 2026-12-04 | yes, t+64.45 s | 1 | 0.17 m | 2/2 | – | – | – | – |
| baseline, 2026-12-29 | yes, t+63.44 s | 1 | 0.17 m | 2/2 (t+68 s) | – | – | – | – |
| alerts only, pass 1 | yes, t+64.46 s | 1 | 0.16 m | 2/2 (t+68.7 s) | **missed** | 1 | 1 / 0 | hold proposed, not approved |
| alerts only, pass 2 | yes, t+64.49 s | 1 | 0.16 m | 2/2 (t+69 s) | **missed** | 1 | 1 / 0 | hold proposed, not approved |
| with fixes, pass 1 | yes, t+115.53 s | 1 | 0.16 m | 2/2 (t+120 s) | **missed** | 1 | 1 / 1 | hold, t+2.3 to t+53.2 s |
| with fixes, pass 2 | yes, t+115.3 s | 1 | 0.16 m | 2/2 (t+120.2 s) | **missed** | 1 | 1 / 1 | hold, t+2.0 to t+52.9 s |

**Reading the tables.** A mid-air crash is centres closer than 1 m, confirmed by skysim's contact
counters on both drones; a drone can still reach its last point after one. The lead time runs from
the alert's first line to the crash. An alert first raised more than 40 s (look-ahead + 10 s) before a
crash does not count for it. A false alarm is an alert with no loss of separation or crash of its
drones in the 40 s after it: with fixes that is also what an alert looks like whose conflict the fix
removed, so **judge false alarms on the alerts-only rows**. A is the drone that keeps its way, B the
one that yields.

## What happened

- **head-on: warned in time, and the fix prevents the crash.** The alert comes about one second after
  both drones start, 18.2 and 18.4 s before they meet. The gateway proposes that B changes its height
  by 23.75 m and waits there until A has passed (of the two flown, one went down and one up). That
  leaves 23.8 m between them and no loss of separation. B's mission ends 34 s later than without it.
- **crossing-90: warned in time, and the fix keeps them 146 m apart.** The lead is 17.3 and 17.4 s.
  The gateway proposes that B holds; B stops near its start point, 146 m from the crossing, and goes
  on when A is through. Its mission ends 21 s later than without the fix.
  - *Without a gateway this scenario does not always end in contact.* Of the five baseline flights of
    the day (two on the bench as it was before this change) one crashed and four passed 0.5 to 1.1 m
    apart; on 2026-12-04 both passes crashed. At 10 m/s two drones only touch when they reach the
    crossing almost together: of these seven flights every one with 25 ms or less between them crashed
    (one baseline, both alerts-only), and none with 63 ms or more. The bench's start command is not
    that exact.
  - So "no crash" alone would prove nothing here. What shows the fix is the distance, 146 m, and no
    loss of separation, which every flight without a fix had.
- **same-pad: missed, and the fix only moves the crash.** This is the result to look at.
  - *Alerts only.* The alert came one second after the start and went to "loss of separation" at
    t+36 s. It was **cleared at t+51 s**, 13.3 and 13.4 s before B came down on A. By then A
    was 1 m above the pad. The gateway compares drones that are in the air (armed, and above 1 m or
    reported in flight), so a drone on the pad, or about to touch it, is no longer something to hit.
  - *With fixes.* B was told to hold at its start point and did, until A had landed. Then the gateway
    sent it on, it flew to the occupied pad and **came down on A at t+115.5 s and t+115.3 s**.
    No alert was active: the only one had been cleared at t+17 s, and none came for the new loss of
    separation at t+93 s or for the crash.
  - The bench counts all four as missed. For the alerts-only flights that needs a note: the alert was
    raised 63 s before the crash and only 40 s count, so it would have been a miss even if it had
    stayed active. It had not: nothing was active in the last 13 s.
- **No false alarm** in the alerts-only flights of any scenario.
- **After a fix the drone can fly faster than its mission says.** On same-pad B's mission sets 8 m/s; sent
  back to its mission, it cruised at 9.9 m/s. The likely cause, not checked, is that the autopilot forgets a
  speed the mission set once it has left AUTO. In the other two scenarios the mission speed is 10 m/s.
- **The monitor kept up.** In every watched flight it read both drones on every tick, the longest gap
  between two ticks was 1.01 s, and it logged no error. All flights ran at 1.0x real time.

## What this does not prove

- **No link in between.** Telemetry goes from the autopilot to the gateway's code on one machine: no
  radio, no VPN, no lost or late messages. MAVROS and the ROS bridge are replaced by the bench's own
  translation of the same messages.
- **Approval takes no time.** `--apply-fixes` answers a proposal in the tick that made it. An operator
  needs seconds, and each of them comes off the lead time.
- **The check before a mission starts was not exercised.** The missions are uploaded straight to the
  autopilots. Whether the gateway would have refused them, same-pad above all, is not measured here.
- **Two drones, three geometries, one fix each.** No fix for a `speed` or a `reroute`, no building,
  no third drone to give way to. The dense scenarios were left out on purpose.
- **The gateway's check for buildings was off.** A fix that sends a drone down, as one did here to 16 m,
  was not checked against what stands there.
- **The climb-out is not watched.** The gateway starts when both drones are on their start points.
- **Few passes.** The tables show every flight that got to its mission: 19 flights, twelve of them watched.
  That is enough to see a pattern, not to give a rate. Pass 1 of head-on was flown before three small
  fixes to the bench's own code (how it ends when a link closes, answers a repeated command and reads
  an empty mission), everything after it with them.

## Commands

```
python3 tools/harness/fleet_bench.py --cook-world
python3 tools/harness/fleet_bench.py --sitl-image skyhub-sitl:dev-4ffeab5 --scenario head-on --out <dir>
#   alerts only: + --gateway-src <gateway source> --gateway-python <gateway python>
#   with fixes:  + --gateway-src <gateway source> --gateway-python <gateway python> --apply-fixes
```

The same for `crossing-90` and `same-pad`, one flight at a time.
