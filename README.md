# Abyssal

> ✨ Dive Deeper — 🔍 Pipeline Inspection • 🎯 Target Tracking • 📡 Sonar Avoidance • 📊 Live Dashboard

![Abyssal — ROV inspecting a subsea pipeline](abyssal-hero.png)

Autopilot firmware for remotely operated underwater vehicles (ROVs) and
submarines, with three additions built on top of it:

| Addition | Location |
|---|---|
| Seabed / pipeline inspection mission | `ArduSub/mode_inspect.cpp`, `ArduSub/inspect_logic.h` |
| Underwater target tracking + sonar obstacle avoidance | `ArduSub/mode_track.cpp`, `ArduSub/track_logic.h` |
| Web monitoring dashboard | `dashboard/` |

## The vehicle

![Abyssal ROV — exploded diagram, annotated with the two new modes](abyssal-rov-diagram.png)

Inspection ROV, 520 × 360 mm. The camera dome runs INSPECT (Mode 22,
seabed / pipeline inspection); the thrusters and sonar run TRACK
(Mode 23, target tracking + sonar avoidance). The web dashboard
(`dashboard/`) monitors both live.

Parts, as labelled on the diagram: Camera Dome (sees the pipeline),
Thrusters (6-DOF movement), LED Light Bar (lights the seabed),
Spotlights (bright forward lights), Frame (holds all parts),
Top Cover (protects the electronics).

The vehicle code is in `ArduSub/` (51 source files, 11,726 lines). The
shared libraries it builds on are in `libraries/` (155 libraries).
See [DISSECTION.md](DISSECTION.md) for a full anatomical breakdown of
the code: every module, the 11 flight modes, the motors, the failsafes,
the parameters, the data flow, and where each addition plugs in.

## What it does

- 6-degree-of-freedom thruster control (`AP_Motors6DOF`, up to 8 thrusters)
- Depth hold, position hold, waypoint missions, guided control
- Surface tracking: hold a fixed distance above the seafloor
- Failsafes: leak, internal pressure, internal temperature, GCS link
  loss, terrain (seafloor) data loss, EKF, radio, crash — with surface
  as the standard safe action
- MAVLink ground-station link (QGroundControl compatible)
- Software-in-the-loop simulation (SITL) for development and testing

## Flight modes

| Number | Mode | Description |
|---|---|---|
| 0 | STABILIZE | Manual angle, no depth hold |
| 1 | ACRO | Manual body-frame angular rates |
| 2 | ALT_HOLD | Manual angle + automatic depth hold |
| 3 | AUTO | Fully automatic mission |
| 4 | GUIDED | Fly to a coordinate / velocity from GCS |
| 7 | CIRCLE | Automatic circular flight |
| 9 | SURFACE | Return to the surface automatically |
| 16 | POSHOLD | Position hold + manual override |
| 19 | MANUAL | Raw pass-through, no stabilization |
| 20 | MOTOR_DETECT | Auto-detect thruster orientation |
| 21 | SURFTRAK | Hold distance above the seafloor |
| 22 | INSPECT | Seabed / pipeline inspection mission |
| 23 | TRACK | Underwater target tracking + sonar avoidance |

## The three additions

### 1. Seabed / pipeline inspection mission (INSPECT, mode 22)

Flies a lawnmower grid over a pipeline corridor at a fixed altitude
above the seabed, triggers the camera every few metres along track, and
returns to the start when the survey is done. Holds position if the
rangefinder input is lost. See `ArduSub/inspect/README.md`.

### 2. Underwater target tracking + sonar obstacle avoidance (TRACK, mode 23)

Follows a moving underwater target at a configured standoff distance
using range/bearing input, while forward sonar / proximity data steers
it around obstacles (slow down in the caution zone, stop in the
critical zone). If the target or the sonar data is lost beyond a
timeout, the vehicle holds, then surfaces. See `ArduSub/track/README.md`.

### 3. Web monitoring dashboard (`dashboard/`)

Standalone Python dashboard (standard library only) showing live ROV
telemetry: depth, pressure, internal temperature, battery, leak status,
mode, position. Reads MAVLink when a link is available, otherwise runs
on a built-in simulated feed so it works with no hardware. See
`dashboard/README.md`.

## Building

See [BUILD.md](BUILD.md). Quick start for SITL (Linux):

```sh
./waf configure --board sitl
./waf sub
```

This produces `build/sitl/bin/ardusub`. Run it with
`Tools/autotest/sim_vehicle.py -v ArduSub`, or run the SITL
integration tests with `Tools/autotest/autotest.py build.Sub test.Sub`.

Unit tests for the two new modes' pure logic (no hardware needed):

```sh
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/inspect_logic_test.cpp -o /tmp/inspect_logic_test && /tmp/inspect_logic_test
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/track_logic_test.cpp -o /tmp/track_logic_test && /tmp/track_logic_test
```

## License

GPLv3, based on ArduPilot — see COPYING.txt. Copyright (C) 2026 Ali Berrehail for the Abyssal modifications and additions.

Copyright (c) 2026 Ali Berrehail.
