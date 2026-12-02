# Abyssal — Code Dissection

Dissection of the Abyssal autopilot code in the working copy
(`~/workspace/abyssal`, upstream HEAD `4d74c38`).
Every number below was counted from the actual code on disk, not estimated.
Firmware version: **V4.8.0-dev** (defined in `ArduSub/version.h`).

## 1. The repository at a glance

| Item | Count |
|---|---|
| Tracked files in the whole repo | 8,616 |
| C++ source files (`.cpp`) | 1,689 |
| C++ headers (`.h`) | 1,626 |
| Python files (`.py`) | 364 |
| Vehicle directories | 6 (ArduCopter, ArduPlane, ArduSub, Rover, Blimp, AntennaTracker) |
| Shared libraries (`libraries/`) | 155 |

Vehicle sizes (source only, no build output):

| Vehicle | Size |
|---|---|
| ArduPlane | 1.7M |
| ArduCopter | 1.6M |
| Rover | 708K |
| **ArduSub** | **664K** |
| AntennaTracker | 312K |
| Blimp | 308K |
| `libraries/` (shared code) | 432M |
| `Tools/` (autotest, scripts) | 92M |

Key point: **Abyssal itself is small. The bulk of the logic lives in the
shared libraries.** Abyssal is 51 source files; the libraries hold 2,862
C++ files (1,377 `.cpp` + 1,485 `.h`).

## 2. The vehicle folder (`ArduSub/`)

`ArduSub/` — **51 tracked source files, 11,726 lines** (37 `.cpp` + 14 `.h`),
plus `ReleaseNotes.txt` (2,302 lines) and `wscript` (build recipe).

### 2.1 Core files

| File | Lines | Role |
|---|---|---|
| `Sub.h` | 650 | The `Sub` class: all members, mode objects, sensor/control objects |
| `Sub.cpp` | 490 | Scheduler table, main loop, setup, `fast_loop` |
| `Parameters.h` | 462 | Parameter enum + all parameter declarations |
| `Parameters.cpp` | 1,085 | Parameter values, defaults, group tables |
| `mode.h` | 421 | `Mode` base class + all mode class declarations + mode numbers |
| `mode.cpp` | 299 | `mode_from_mode_num()`, `set_mode()`, `exit_mode()` |
| `defines.h` | 158 | Failsafe constants, yaw modes, logging masks |
| `config.h` | 230 | Compile-time defaults (loop rate, depths, speeds) |
| `failsafe.cpp` | 556 | Every failsafe check and action |
| `system.cpp` | 290 | Init, arming checks, main loop helpers |
| `sensors.cpp` | 85 | Sensor reads (baro, compass, rangefinder) |
| `Attitude.cpp` | 163 | Attitude controller glue |
| `motors.cpp` | 194 | Motor output, arming, throttle handling |
| `actuators.cpp` / `actuators.h` | 147 / 28 | Servo/actuator outputs (gripper, lights, camera mount) |
| `commands.cpp` | 43 | Mission command dispatch entry points |
| `commands_logic.cpp` | 661 | All 22 mission commands (waypoint, loiter, ROI, camera, …) |
| `Log.cpp` | 305 | Dataflash log definitions |
| `joystick.cpp` | 913 | Pilot input: MAVLink `MANUAL_CONTROL`, RC override, buttons |
| `radio.cpp` | 143 | RC input handling |
| `terrain.cpp` | 31 | Terrain (seafloor) data handling |
| `surface_bottom_detector.cpp` | 115 | Detects surfaced / on-bottom states |
| `fence.cpp` | 55 | Geofence checks |
| `inertia.cpp` | 22 | Inertial navigation helpers |
| `turn_counter.cpp` | 28 | Counts full rotations (tether management) |
| `script_button.cpp` / `.h` | 47 / 34 | Lua-script button interface |
| `AP_Arming_Sub.cpp` / `.h` | 198 / 22 | Vehicle-specific arming checks |
| `AP_State.cpp` | 1 | State stub |
| `UserCode.cpp` | 44 | User hook (empty by default) |
| `UserVariables.h` | 17 | User variables (empty by default) |
| `RC_Channel_Sub.cpp` / `.h` | 91 / 96 | RC channel mapping (6 input channels + aux) |
| `GCS_Sub.h` / `GCS_Sub.cpp` | 40 / 92 | Ground-station link object |
| `GCS_MAVLink_Sub.h` / `GCS_MAVLink_Sub.cpp` | 85 / 987 | MAVLink message handling specific to Sub |
| `version.h` | 20 | Firmware version strings |

### 2.2 The `Sub` class (`Sub.h`)

`class Sub : public AP_Vehicle` — one global object (`Sub sub;`).
The members that matter:

| Member | Type | Role |
|---|---|---|
| `motors` | `AP_Motors6DOF` | Thruster mixing and output |
| `attitude_control` | `AC_AttitudeControl_Sub` | Roll/pitch/yaw rate + angle PIDs |
| `pos_control` | `AC_PosControl` | 3D position + velocity + depth PIDs |
| `mission` | `AP_Mission` | Stored mission (waypoints, commands) |
| `terrain` | `AP_Terrain` | Seafloor height database |
| `leak_detector` | `AP_LeakDetector` | Leak sensor input |
| `battery` | `AP_BattMonitor` | Voltage / current / remaining capacity |
| `camera` | `AP_Camera` | Photo/video trigger |
| `camera_mount` | `AP_Mount` | Camera gimbal |
| `ahrs_view` | `AP_AHRS_View` | Attitude/heading estimate view |
| `mode_manual` … `mode_surftrak` | `Mode*` | One object per flight mode |
| `flightmode` | `Mode*` | The currently active mode |
| `control_mode` | `Mode::Number` | The currently active mode number |

Sensors come from the base class `AP_Vehicle` (`libraries/AP_Vehicle/AP_Vehicle.h`):
`gps`, `barometer` (pressure → depth), `ins` (accelerometers/gyros),
`ahrs` (attitude + position estimate, EKF3). Compass, rangefinder and
temperature sensor are also attached through the base vehicle.

## 3. The 9 modes (+ 2)

Mode numbers live in `Mode::Number` (`ArduSub/mode.h`). Mode 30 is
reserved for offboard (external/Lua) control.

| Number | Mode | File | Lines | What it does |
|---|---|---|---|---|
| 0 | STABILIZE | `mode_stabilize.cpp` | 69 | Manual angle, no depth hold |
| 1 | ACRO | `mode_acro.cpp` | 42 | Manual body-frame angular rates |
| 2 | ALT_HOLD | `mode_althold.cpp` | 130 | Manual angle + automatic depth hold |
| 3 | AUTO | `mode_auto.cpp` | 586 | Fully automatic mission (waypoints) |
| 4 | GUIDED | `mode_guided.cpp` | 877 | Fly to a coordinate / velocity from GCS |
| 7 | CIRCLE | `mode_circle.cpp` | 91 | Automatic circular flight |
| 9 | SURFACE | `mode_surface.cpp` | 64 | Return to the surface automatically |
| 16 | POSHOLD | `mode_poshold.cpp` | 134 | Position hold + manual override |
| 19 | MANUAL | `mode_manual.cpp` | 35 | Raw pass-through, no stabilization |
| 20 | MOTOR_DETECT | `mode_motordetect.cpp` | 174 | Auto-detect thruster orientation |
| 21 | SURFTRAK | `mode_surftrak.cpp` | 176 | Hold distance above the seafloor |

Mode switching: `Sub::set_mode()` (`mode.cpp`) → `mode_from_mode_num()`
returns the mode object → `init()` checks preconditions (GPS, altitude)
→ `exit_mode()` cleans up the old mode → `flightmode->run()` is called
every fast-loop tick from `update_flight_mode()`.

GUIDED is the base of AUTO (`class ModeAuto : public ModeGuided`).
SURFTRAK is a variant of ALT_HOLD (`class ModeSurftrak : public ModeAlthold`).
POSHOLD also extends ALT_HOLD. This inheritance is the pattern the new
modes follow.

## 4. Motors — AP_Motors6DOF

`libraries/AP_Motors/AP_Motors6DOF.{h,cpp}` — 6-degree-of-freedom
thruster mixing. Each thruster gets six factors: roll, pitch, yaw,
throttle (vertical), forward, lateral. The mixer sums the factors
× the demanded motion and outputs one PWM value per thruster.

Frame types (`AP_Motors6DOF.h` lines 25–33) and thruster counts
(counted from `add_motor_raw_6dof` calls in `AP_Motors6DOF.cpp`):

| Frame | Thrusters | Notes |
|---|---|---|
| `SUB_FRAME_BLUEROV1` | 6 | Original BlueROV |
| `SUB_FRAME_VECTORED` | 6 | Vectored, 4 horizontal + 2 vertical |
| `SUB_FRAME_VECTORED_6DOF` | 8 | BlueROV2 Heavy — full 6-DOF control |
| `SUB_FRAME_VECTORED_6DOF_90DEG` | 8 | 6-DOF, thrusters rotated 90° |
| `SUB_FRAME_SIMPLEROV_3` | 3 | Minimal 3-thruster ROV |
| `SUB_FRAME_SIMPLEROV_4` / `SIMPLEROV_5` | 5 | 5-thruster ROVs |
| `SUB_FRAME_CUSTOM` | user-defined | Factors set by parameters |
| **Total built-in motor definitions** | **36** | |

The standard research/industry frame is `VECTORED_6DOF` (8 thrusters):
4 vectored horizontal thrusters (forward/lateral/yaw) + 4 vertical
thrusters (throttle/roll/pitch).

## 5. Failsafes (`failsafe.cpp`, 556 lines; constants in `defines.h`)

`mainloop_failsafe_check()` runs every loop and calls each check:

| Failsafe | Check function | Trigger | Actions |
|---|---|---|---|
| GCS link lost | `failsafe_gcs_check()` | No heartbeat for `FS_GCS_TIMEOUT_S` = 5.0 s | Warn / disarm / hold / surface |
| Leak | `failsafe_leak_check()` | `leak_detector` active | Warn / surface |
| Internal pressure | `failsafe_internal_pressure_check()` | Pressure > `FS_PRESS_MAX_DEFAULT` = 105,000 Pa | Warn |
| Internal temperature | `failsafe_internal_temperature_check()` | Temp > `FS_TEMP_MAX_DEFAULT` = 62 °C | Warn |
| EKF / estimation | `failsafe_ekf_check()` | Compass/variance over threshold (default 0.8) | Warn / disarm |
| Terrain (seafloor) | `failsafe_terrain_check()` | Rangefinder unhealthy or terrain data missing > `FS_TERRAIN_TIMEOUT_MS` = 1,000 ms | Disarm / hold / surface |
| Radio / throttle | `failsafe_radio_on_event()` | Throttle failsafe | Warn / surface |
| Pilot input lost | `failsafe_pilot_input_check()` | No pilot input for timeout | Warn / disarm |
| Crash | `failsafe_crash_check()` | Impact detected | Warn / disarm |
| Battery | `handle_battery_failsafe()` | Low voltage / capacity | (action per parameter) |

Recovery: terrain failsafe waits `FS_TERRAIN_RECOVER_TIMEOUT_MS` = 10,000 ms
for valid rangefinder data before recovering.

These failsafes are what make Abyssal different from a copter: a leak,
an over-pressure enclosure, or a lost seafloor reading are all
first-class failure modes, and "surface" is the standard safe action
(no "land" — the vehicle goes up, not down).

## 6. Parameters (`Parameters.h` / `Parameters.cpp`)

- **46 `GSCALAR` + 2 `AP_GROUPINFO` entries** in the main parameter
  table (`Parameters.cpp`).
- Parameter indices are an enum in `Parameters.h` (`k_param_*`),
  ending at `k_param__gcs = 258`. Indices are permanent: changing one
  breaks stored user configurations.
- **Free indices 253–256** sit between `k_param_failsafe_throttle_value`
  (252) and `k_param_vehicle` (257). These are the slots the new
  additions use (see §10).
- Parameter groups (sub-libraries with their own tables): `PRX`
  (AP_Proximity, index 2 in `ParametersG2`), camera, mount, terrain,
  battery, rangefinder, GPS, compass, baro, AHRS, motors, etc.
- Every parameter carries `@Param` / `@DisplayName` / `@Description` /
  `@Range` / `@Units` / `@User` documentation annotations above its
  `AP_GROUPINFO` line.
- Examples: `SURFTRAK_DEPTH` (default −50 cm — Surftrak stays below
  this depth), `PILOT_SPEED` (default 200 cm/s), `FS_LEAK_ENABLE`,
  `FS_PRESS_MAX`, `FS_TEMP_MAX`.

## 7. GCS / MAVLink (`GCS_Sub.*`, `GCS_MAVLink_Sub.*`)

- `GCS_MAVLink_Sub.cpp` (987 lines) — Sub-specific MAVLink handling.
  Sub itself handles **5 message IDs**: `RC_CHANNELS_OVERRIDE`,
  `SET_ATTITUDE_TARGET`, `SET_POSITION_TARGET_GLOBAL_INT`,
  `SET_POSITION_TARGET_LOCAL_NED`, `SYS_STATUS`. Everything else
  (heartbeat, parameters, missions, commands) is handled by the shared
  `GCS_MAVLink` library.
- `GCS_Sub` — the ground-station link object (telemetry rates, streams).
- `joystick.cpp` (913 lines) — pilot input path: joystick / gamepad
  via QGroundControl sends `MANUAL_CONTROL` MAVLink messages; Sub maps
  them to the 6 motion axes (roll, pitch, yaw, throttle, forward,
  lateral) plus buttons (arm, mode, camera, lights, gripper).
- Telemetry out: attitude, depth, battery, leak state, mode, position,
  rangefinder distance — all standard MAVLink streams the dashboard
  reads (see §10.3).

## 8. Shared libraries (the 155)

`libraries/` holds 155 libraries: 132 `AP_*`, 11 `AC_*`, plus a few
others. The ones Abyssal actually depends on:

| Library | Role in Abyssal |
|---|---|
| `AP_HAL` / `AP_HAL_SITL` / `AP_HAL_ChibiOS` / `AP_HAL_Linux` | Hardware abstraction; SITL is the simulator HAL |
| `AP_AHRS` (+ `AP_NavEKF3`) | Attitude + position estimation (EKF sensor fusion) |
| `AP_InertialSensor` | IMU drivers (accel/gyro) |
| `AP_Baro` | Pressure sensor → depth |
| `AP_Compass` | Magnetometer → heading |
| `AP_GPS` | GPS (surface position / GPS-for-yaw) |
| `AP_RangeFinder` | Downward/forward sonar or laser distance |
| `AP_BattMonitor` | Battery voltage/current |
| `AP_LeakDetector` | Leak sensor |
| `AP_TemperatureSensor` | Internal temperature |
| `AP_Terrain` | Seafloor height database |
| `AP_Motors` | `AP_Motors6DOF` thruster mixing |
| `AP_Mission` | Stored mission commands |
| `AC_AttitudeControl` | `AC_AttitudeControl_Sub` — attitude PIDs |
| `AC_PosControl` | 3D position/velocity/depth PIDs |
| `AC_WPNav` | Waypoint navigation (used by AUTO/GUIDED) |
| `AP_Camera` | Photo/video trigger (`MAV_CMD_DO_SET_CAM_TRIGG_DIST`, …) |
| `AP_Proximity` | Obstacle distance database (sonar/lidar) — wired only as a `PRX` parameter subgroup in Sub; no direct use in Abyssal code yet |
| `AP_JSButton` | Joystick button functions |
| `AP_Fence` | Geofence |
| `AP_Logger` | Dataflash logging |
| `AP_Arming` | Arming state machine |
| `GCS_MAVLink` | Shared MAVLink ground-station code |
| `SITL` | Simulation backends (physics, sensors, motors) |

`ArduSub/wscript` lists the vehicle-specific libraries it links:
`AC_AttitudeControl`, `AC_WPNav`, `AP_Camera`, `AP_JSButton`,
`AP_LeakDetector`, `AP_Motors`, `AP_TemperatureSensor`, on top of the
common vehicle libraries.

## 9. Data flow — sensors → estimation → control → motors

```
SENSORS (hardware / SITL)
  IMU (accel+gyro) ─────────────┐
  Barometer (pressure→depth)    │
  Compass (heading)             │   AP_HAL (400 Hz scheduler)
  GPS (surface position)        │
  Rangefinder (seafloor dist)   │   read_rangefinder @ 20 Hz
  Leak / Temp / Battery         │
                                ▼
ESTIMATION
  AP_AHRS + AP_NavEKF3 ──► attitude, depth, velocity, position
  AP_Terrain ────────────► seafloor height under the vehicle
  surface_bottom_detector ─► surfaced / on-bottom flags
                                ▼
CONTROL (mode->run(), every fast-loop tick, MAIN_LOOP_RATE 400 Hz)
  Mode (e.g. SURFTRAK / POSHOLD / AUTO)
    → AC_PosControl (position / velocity / depth PIDs)
    → AC_WPNav (waypoint following, AUTO/GUIDED)
    → AC_AttitudeControl_Sub (roll/pitch/yaw PIDs)
                                ▼
OUTPUT
  AP_Motors6DOF ──► 6-factor mixing ──► PWM to ESCs (thrusters)
                                │
GCS / LOGGING (parallel scheduler tasks)
  GCS update @ 400 Hz (MAVLink in/out) · Logger @ 400 Hz
  Camera update @ 50 Hz · GPS update @ 50 Hz · RC @ 50 Hz
```

Main loop: `MAIN_LOOP_RATE` = **400 Hz** (`ArduSub/config.h:16`).
Scheduler tasks (`Sub.cpp`): `update_flight_mode` on the fast loop;
`fifty_hz_loop` / `rc_loop` @ 50 Hz; `read_rangefinder` @ 20 Hz;
`update_altitude` @ 10 Hz; `three_hz_loop` @ 3 Hz; `one_hz_loop` @ 1 Hz;
GCS receive/send and logger @ 400 Hz.

Mission execution: `AP_Mission` stores commands; `commands_logic.cpp`
implements **22 `MAV_CMD_*` commands** (waypoint, loiter, ROI, land,
guided limits, camera trigger distance, mount control, …). AUTO mode
walks the mission list; each command has `start_command` /
`verify_command`.

Testing: `Tools/autotest/ardusub.py` (1,991 lines, 43 test methods:
`AltitudeHold`, `Surftrak`, `SimTerrainSurftrak`, `PositionHold`,
`GCSFailsafe`, `ThrottleFailsafe`, `DiveMission`, `TerrainMission`, …).
Build: `./waf configure --board sitl` then `./waf sub`
(produces `build/sitl/bin/ardusub`); run with
`Tools/autotest/sim_vehicle.py -v ArduSub`.

## 10. Where the three additions plug in

### 10.1 Addition 1 — Seabed / pipeline inspection mission

| Piece | Location |
|---|---|
| New mode number | `INSPECT = 22` in `Mode::Number` (`ArduSub/mode.h`) |
| Mode class | `ModeInspect : public ModeAlthold` in `ArduSub/mode_inspect.h` — name `"Inspect"`, short name `"INSP"`, requires GPS + altitude, autopilot mode |
| Mode implementation | `ArduSub/mode_inspect.cpp` — `init()` validates the rangefinder, `run()` drives the mission |
| Pure logic (testable without hardware) | `ArduSub/inspect_logic.h` — corridor waypoint grid, mission state machine (IDLE → TRANSIT → SURVEY → HOLD → RETURN → DONE), altitude-above-seabed controller, photo trigger spacing |
| Registration | `mode.cpp` `mode_from_mode_num()` case + `Sub.h` member `mode_inspect` + friend class |
| Parameters (free indices 253–255) | `INSPECT_ALT_M`, `INSPECT_SPEED_M`, `INSPECT_PHOTO_M` |
| Reused vehicle machinery | `AC_PosControl` terrain offset (same mechanism as SURFTRAK), `AP_Camera` (`sub.camera`, 50 Hz update task) for photo triggers, `sub.rangefinder_state` (20 Hz `read_rangefinder` task), `AP_Mission` command set as reference |

State machine: the vehicle transits to the corridor start, flies a
lawnmower grid over the pipeline at a fixed altitude above the seabed,
triggers the camera every `INSPECT_PHOTO_M` metres along track, holds
position (`HOLD`) if the rangefinder/DVL input is lost, and returns to
the start (`RETURN`) when the survey is done or aborted.

### 10.2 Addition 2 — Underwater target tracking + sonar obstacle avoidance

| Piece | Location |
|---|---|
| New mode number | `TRACK = 23` in `Mode::Number` (`ArduSub/mode.h`) |
| Mode class | `ModeTrack : public ModeAlthold` in `ArduSub/mode_track.h` — name `"Track"`, short name `"TRCK"`, requires GPS + altitude, autopilot mode |
| Mode implementation | `ArduSub/mode_track.cpp` — `init()` validates position + proximity, `run()` drives tracking + avoidance each tick |
| Pure logic (testable without hardware) | `ArduSub/track_logic.h` — range/bearing → relative position, standoff-distance velocity controller (approach / hold / back-off with deadband), sonar avoidance (caution slows, critical stops), failsafe state machine (TRACKING → HOLD → SURFACE) |
| Registration | `mode.cpp` `mode_from_mode_num()` case + `Sub.h` member `mode_track` + friend class |
| Parameters (free index 256) | `TRACK_DIST_M` (standoff distance) |
| Reused vehicle machinery | `AP_Proximity` (already a `PRX` parameter subgroup in `ParametersG2`; the mode reads its sector distances), forward rangefinder (`sub.rangefinder_state`), `AC_PosControl` velocity control, existing failsafe path — loss of target or sonar beyond timeout ends in `SURFACE` mode, the same safe action the built-in failsafes use |

Failsafe rule: losing the target never commands motion toward the last
known position at full speed — the vehicle holds, then surfaces.

### 10.3 Addition 3 — Web monitoring dashboard

| Piece | Location |
|---|---|
| Folder | `dashboard/` (standalone, no C++ changes to Abyssal) |
| Server | `dashboard/server.py` — Python standard library only (`http.server`); serves the page + `/api/telemetry` + `/api/health` |
| Page | `dashboard/index.html` — self-contained page, no CDN; polls telemetry every second |
| Simulated feed | `dashboard/sim_feed.py` — generates depth, pressure, internal temperature, battery, leak, mode, position, so the dashboard runs with no hardware |
| Live feed | `dashboard/mavlink_feed.py` — optional `pymavlink` reader (HEARTBEAT mode, VFR_HUD depth, SCALED_PRESSURE, SYS_STATUS battery, GLOBAL_POSITION_INT); falls back to the simulated feed when `pymavlink` is missing |
| Telemetry shown | Depth, pressure, internal temperature, battery (voltage/current), leak status, mode, position (lat/lon + heading), altitude above seabed |

The dashboard talks to the vehicle over MAVLink (UDP 14550, same link
QGroundControl uses) and never modifies Abyssal code, so it cannot
break the firmware build.

## 11. Honest limits of this dissection

- Counts were taken from the working copy at upstream HEAD `4d74c38`.
- Line counts are raw `wc -l` (blank lines and comments included).
- The dissection describes the code as written. It does not verify
  runtime behavior — no hardware (ROV, Pixhawk, sonar, DVL) is attached
  here, and no SITL run was done for this document. Build and test
  results are reported separately in stage 3.
