# Quadplane airframe: an ArduPlane VTOL in skysim (TASK-3860)

Beside the X quad, skysim flies a quadplane: four lift motors, a forward motor, control surfaces and
a wing that stalls. A real, unmodified `arduplane --model json` with ArduPilot's own
`quadplane.parm` takes off vertically, changes over to forward flight, flies a mission on the wing,
changes back and lands on its dock. The airframe is chosen per vehicle, at spawn:

```bash
./build/skysim --vehicles 1 --frame quadplane --rangefinder --dt 0.00125 --api-port 8642
curl -X POST localhost:8642/vehicles -d '{"instance":3,"frame":"quadplane"}'   # beside X quads
$ARDUPILOT_ROOT/build/sitl/bin/arduplane --model json:127.0.0.1 -I 0 --home 42.1403890,24.7645490,164,0 \
  --defaults $ARDUPILOT_ROOT/Tools/autotest/default_params/quadplane.parm,tools/harness/params/quadplane.parm
```

Without `frame` a vehicle is the X quad it always was. A name skysim does not know is a `400` that
spawns nothing, and the spawn reply and `GET /vehicles` name the `frame` they made. `launch_process`
starts an arducopter, so a quadplane refuses it.

What the gateway and skyhub_core set to use it:
[SKYHUB_INTEGRATION.md](SKYHUB_INTEGRATION.md#flying-a-simulated-vtol-core-gateway).

## The airframe

`src/vehicle/quadplane.{h,cpp}`. It is the one ArduPilot's built-in `--model quadplane` flies, so
`quadplane.parm`'s gains and speeds fit it. Citations are ArduPilot at the `Copter-4.7.0` tag, as in
[PROTOCOL.md](PROTOCOL.md); the full list of coefficients, each with its source, is in the header.

| Servo output | Drives | Source |
|---|---|---|
| 1, 2, 3, 4 | aileron, elevator, forward throttle, rudder | `ArduPlane/Parameters.cpp:1347-1350` |
| 5, 6, 7, 8 | lift motors 1-4, X order (front right, rear left, front left, rear right) | `ArduPlane/quadplane.cpp:670`, `SIM_QuadPlane.cpp:30,101` |
| 10, 11 | gimbal pitch and yaw, as on the X quad | `src/vehicle/gimbal.h` |

| | Value | Source |
|---|---|---|
| mass | 4.5 kg | `SIM_Frame.h:85`, `SIM_QuadPlane.cpp:107` |
| lift motors | 0.35 m from the centre, 1.8 x the weight together | `SIM_Motor.cpp:188,204-218`, `SIM_Frame.cpp:605-617` |
| forward motor | 28.0 N at full throttle | `SIM_Plane.cpp:41-47` |
| wing | 1.88 m span, 0.45 m² area, stall at 27° | `SIM_Plane.h:49-91` |
| surfaces, forward throttle | first-order servo lag, 0.14 s | `ServoModel.cpp:32,59` |

The reply carries one key more than a quad's, `airspeed`: what a pitot tube along the nose reads
([PROTOCOL.md](PROTOCOL.md#airspeed-task-3860)). The battery drains on the lift motors plus 20 A at
full forward throttle (`SIM_QuadPlane.cpp:150-151`). Camera, gimbal, RTSP stream, survey stills,
dock marker, rangefinders, wind and collisions are the X quad's code, unchanged.

**Where it is not the reference.** Past the stall the wing's drag is a flat plate's: the reference
keeps the induced drag of an unstalled wing, a coefficient over 20 when the wind comes from behind a
hover. The air loads take the true airspeed with the density, where the reference takes the equivalent
airspeed and so counts the density twice (1.6 % less at 164 m). The wing takes the air along its chord
only: the reference's takes a wind on the beam too, and pushes a hovering aircraft up or down. Sideslip and the pitching moment have no jump
when the air comes from the tail. Lift thrust
does not sag with the battery, as the X quad's does not. The collision box is the span wide and
0.2 m high, both from the reference, and 1 m long, which is our choice: the reference has no length.

## Flown

`tools/harness/vtol_conformance.py`, 2026-12-23, `arduplane` 4.8.0-dev (`1f8b59ae`, the SkyHub dev
SITL image's) with `quadplane.parm` and `tools/harness/params/quadplane.parm`, 800 Hz physics, 400 Hz
loop. Every round is two flights. Positions are skysim's own, not the autopilot's estimate.

- **mission**: AUTO vertical takeoff to 55 m, transition, four waypoints round a 550 x 300 m box,
  transition back, `NAV_VTOL_LAND` at home.
- **QRTL**: QLOITER climb and a 20 s hover 12.7 m over the dock, AUTO to the first waypoint, QRTL.

| Run | Flight | Height lost, to forward / to hover | Cruise airspeed | Cruise height | Landed from home |
|---|---|---|---|---|---|
| 3 rounds in a row, 1 | mission | 2.30 / 0.00 m | 24.0-26.3 m/s | 53.3-58.0 m | **0.101 m** |
| | QRTL | 0.00 / 0.00 m | 19.5-26.0 m/s | climbing to 55.6 m | **0.053 m** |
| 2 | mission | 2.15 / 0.00 m | 24.0-26.3 m/s | 53.3-58.0 m | **0.090 m** |
| | QRTL | 0.00 / 0.00 m | 19.5-26.0 m/s | climbing to 55.4 m | **0.050 m** |
| 3 | mission | 2.45 / 0.00 m | 24.0-26.3 m/s | 53.3-57.9 m | **0.094 m** |
| | QRTL | 0.00 / 0.00 m | 19.5-26.0 m/s | climbing to 55.3 m | **0.063 m** |
| demo city, camera on | mission | 2.16 / 0.00 m | 24.0-26.3 m/s | 53.4-58.1 m | **0.120 m** |
| | QRTL | 0.00 / 0.00 m | 19.5-26.0 m/s | climbing to 55.6 m | **0.028 m** |
| the SITL image's own `sitl.sh`, interactive, real time | mission | 2.05 / 0.00 m | 23.9-26.3 m/s | 53.2-57.8 m | **0.098 m** |
| | QRTL | 0.00 / 0.00 m | 19.6-26.0 m/s | climbing to 55.6 m | **0.054 m** |
| wind 4.5 m/s, gusts 1 m/s, 1 | mission | 2.96 / 0.75 m | 22.9-28.4 m/s | 52.2-58.4 m | **0.432 m** |
| | QRTL | 0.00 / 0.00 m | 23.5-25.9 m/s | climbing to 29.7 m | **0.218 m** |
| 2 | mission | 2.98 / 0.60 m | 22.9-28.8 m/s | 51.8-58.1 m | **0.520 m** |
| | QRTL | 0.00 / 0.00 m | 23.3-25.7 m/s | climbing to 28.2 m | **0.283 m** |
| 3 | mission | 2.93 / 0.76 m | 22.9-28.4 m/s | 52.2-58.4 m | **0.427 m** |
| | QRTL | 0.00 / 0.00 m | 23.7-26.0 m/s | climbing to 30.3 m | **0.208 m** |

No crash, failsafe or EKF message, and no building contact, in any of them. A transition to forward
flight takes 9-10 s and is over at about 18 m/s; a mission is 186 s, a QRTL flight 135 s. The wind
rows, and again three calm rounds and one in the demo city (0.04 to 0.11 m from home), were flown with the
wing taking the air along its chord only; before that, landings in these gusts were 1.3 to 3.5 m off.

Hovering 12.9 m over its dock at heading 0.3 deg the RTSP frame and a `still.jpg?gimbal=1` both show
marker 228 upright and within 7 px of the centre, as [DOCK_MARKER.md](DOCK_MARKER.md) says; the SITL's
rangefinder read 12.91 m at a true 12.912 m. The pictures below are the pilot camera's
(`camera.jpg`, 1920x1080, HFOV 81) in the demo city run.

| | |
|---|---|
| **Hover over the dock**, 12.6 m up, heading 22 deg (so north, and the marker, lean 21 deg to the left) | ![hover](quadplane/hover.jpg) |
| **Forward flight**, 55 m up, 25.0 m/s, heading south, gimbal 30 deg down | ![forward flight](quadplane/forward_flight.jpg) |
| **Landing**, 5.0 m up, marker 228 with 11 inside it | ![landing](quadplane/landing.jpg) |

**Set `Q_RTL_ALT`.** At ArduPlane's default of 15 m a QRTL in the demo city flew into the side of a
50 m building: a real collision, counted in `building_contacts`. The overlay sets 55.

## Not simulated, not proven

- Precision landing on the marker (skyhub_core's aruco_landing) has not been flown with a VTOL: the
  flights above land on GPS. The picture it would read is proven, the landing is not.
- No real airframe was matched. The numbers are ArduPilot's reference quadplane, not a product's.
- Ice, propeller wash over the wing, ground effect, structural limits and a battery sag that weakens
  the motors are not modelled. A tiltrotor or a tailsitter is not either.
- Beside X quads: one arducopter and one arduplane, both spawned with `POST /vehicles`, hovered 12 m up
  and 5 m apart in one world and landed on their own homes (the quadplane 0.12 m off). A larger mixed
  fleet was not flown.
