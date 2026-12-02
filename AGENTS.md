# Abyssal

Autopilot firmware for remotely operated underwater vehicles (ROVs) and
submarines, with three additions built on top of it. See
[DISSECTION.md](DISSECTION.md) for the full breakdown of the code.

## What this project is

A vehicle autopilot (Abyssal) plus three additions:

| Addition | Location |
|---|---|
| Seabed / pipeline inspection mission (INSPECT, mode 22) | `ArduSub/mode_inspect.cpp`, `ArduSub/inspect_logic.h` |
| Underwater target tracking + sonar avoidance (TRACK, mode 23) | `ArduSub/mode_track.cpp`, `ArduSub/track_logic.h` |
| Web monitoring dashboard | `dashboard/` |

The vehicle code is in `ArduSub/` (51 source files, 11,726 lines).
The shared libraries are in `libraries/` (155 libraries).

## Layout

- `ArduSub/` — vehicle code: modes (`mode_*.cpp`), parameters
  (`Parameters.cpp`/`.h`), GCS/MAVLink (`GCS_Sub.*`,
  `GCS_MAVLink_Sub.*`), failsafes (`failsafe.cpp`), `wscript`
- `libraries/` — shared libraries (`AP_*`, `AC_*`): sensors, EKF,
  controllers, motors, MAVLink, HAL
- `Tools/autotest/` — SITL integration tests (`ardusub.py`)
- `dashboard/` — standalone Python monitoring dashboard
- `DISSECTION.md` — anatomical breakdown of the code

## Working on an addition

Each addition has its own README — read the nearest one before working
in it. The additions are additive: they do not rewrite the core
vehicle code or the shared libraries.

- New flight modes follow the existing mode structure: a class in
  `ArduSub/mode_<name>.h` / `mode_<name>.cpp` derived from
  `ModeAlthold`, a number in the `Mode::Number` enum in `mode.h`,
  a case in `mode_from_mode_num()` in `mode.cpp`, and a member object
  in `Sub.h`.
- Pure logic goes in a standalone header with no framework includes,
  so it can be unit-tested on the host with plain `g++`
  (`ArduSub/tests/*_test.cpp`).
- New parameters use the free indices at the end of the `k_param_*`
  enum in `ArduSub/Parameters.h` (253–256). Never renumber an existing
  parameter: indices are baked into stored user configurations.
- Mutations in modes go through the position controller, not direct
  motor calls.

## Code style

- C++: 4 spaces, no tabs, `#pragma once`, Linux/K&R braces
- Methods `snake_case`, classes `AP_`/`AC_` prefix + PascalCase
- `GCS_SEND_TEXT()` for user-facing messages, not `printf`
- `AP_HAL::millis()` / `AP_HAL::micros()` for time, never platform calls
- Python: `AP_FLAKE8_CLEAN` marker, max line length 127
- No emojis
- English only

## Commands

```bash
./waf configure --board sitl   # configure for SITL
./waf sub                       # build Abyssal (build/sitl/bin/ardusub)
Tools/autotest/sim_vehicle.py -v ArduSub   # run SITL
Tools/autotest/autotest.py build.Sub test.Sub   # SITL integration tests
```

Unit tests for the new modes' pure logic (host, no hardware):

```bash
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/inspect_logic_test.cpp -o /tmp/inspect_logic_test && /tmp/inspect_logic_test
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/track_logic_test.cpp -o /tmp/track_logic_test && /tmp/track_logic_test
```

## Rules

- Never fabricate test results. Report exact pass counts and the exact
  build result. If a build or test did not run, say so plainly.
- Never invent APIs, parameters, or MAVLink messages. Verify every call
  against the actual source in this tree.
- Do not modify `modules/` (git submodules).
- Do not change existing parameter indices.
- English only everywhere — code, comments, UI, README, docs.
