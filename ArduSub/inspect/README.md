# INSPECT mode - seabed / pipeline inspection mission

INSPECT flies a lawnmower (boustrophedon) grid over a pipeline corridor,
holding a fixed altitude above the seabed with the downward rangefinder and
taking a photo at regular intervals along each survey lane.

## Files

| File | Purpose |
| --- | --- |
| `../inspect_logic.h` | Pure mission logic, no vehicle-framework includes, host-testable |
| `../mode_inspect.h` | `ModeInspect : public ModeAlthold` declaration |
| `../mode_inspect.cpp` | Mode wiring to the vehicle (wp_nav, position control, camera) |
| `../tests/inspect_logic_test.cpp` | Standalone unit test harness for `inspect_logic.h` |

## How a mission runs

The corridor starts at the position where the mode is entered and runs along
the heading at entry. Lanes run parallel to the pipeline, spaced across the
corridor width; adjacent lanes are flown in opposite directions so the
vehicle never backtracks. Each lane contributes two waypoints (its ends).

State machine (`inspect::MissionStateMachine`):

```
IDLE --start()--> TRANSIT --first waypoint reached--> SURVEY
SURVEY --sensor lost--> HOLD --sensor recovered--> SURVEY
SURVEY --complete / abort--> RETURN --start point reached--> DONE
```

- **TRANSIT**: flies to the first grid waypoint.
- **SURVEY**: follows the grid. Distance travelled along the lane is tracked
  and the camera fires every `INSPECT_PHOTO_M` metres.
- **HOLD**: the rangefinder/DVL input is lost, so the vehicle holds position
  and depth until the sensor recovers, then resumes the state it came from
  (TRANSIT or SURVEY).
- **RETURN**: the survey is done or the operator aborted
  (`ModeInspect::abort_mission()`); the vehicle flies back to the position
  where the mode was entered.
- **DONE**: terminal state; the vehicle holds position.

Altitude above the seabed is held by a proportional controller
(`inspect::AltitudeController`): vertical velocity = kp * (desired - current
rangefinder altitude), clamped to +/-0.5 m/s. The velocity command overrides
the waypoint controller's vertical target each tick, so the vertical axis
always follows the rangefinder while the horizontal axis follows the
waypoint controller. With no healthy rangefinder reading the climb rate is
zero and the vehicle holds its current depth.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `INSPECT_ALT_M` | 2.0 m | Altitude to hold above the seabed |
| `INSPECT_SPEED_M` | 0.5 m/s | Survey speed (waypoint controller speed) |
| `INSPECT_PHOTO_M` | 5.0 m | Distance along a survey lane between photos |

The parameters are registered (`Parameters.h` / `Parameters.cpp`,
indices 253–255) and wired into `mode_inspect.cpp`. The corridor
geometry stays fixed in `mode_inspect.cpp` (50 m long, 10 m wide,
2 m lane spacing).

## Camera

Photos are taken with `AP_Camera::take_picture()` (`sub.camera`), the same
interface the rest of Abyssal uses. If the camera is not enabled
(`AP_CAMERA_ENABLED`), the trigger is a no-op and the mission still runs.

## Integration (done)

- `INSPECT = 22` added to `Mode::Number` in `mode.h`.
- `ModeInspect mode_inspect;` member in `Sub` (`Sub.h`) and a
  `Mode::Number::INSPECT` case in `Sub::mode_from_mode_num()`
  (`mode.cpp`).
- `INSPECT_ALT_M`, `INSPECT_SPEED_M`, `INSPECT_PHOTO_M` registered in
  `Parameters.h` / `Parameters.cpp` and wired into `mode_inspect.cpp`.
- Still to verify: the SITL build (`./waf sub`) and a SITL mission run.

## Tests

```sh
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/inspect_logic_test.cpp -o /tmp/inspect_logic_test
/tmp/inspect_logic_test
```

Result: **45/45 tests passed** (grid generation, state machine transitions,
altitude controller sign and clamping, photo trigger spacing).

## Honest limits

- **No hardware or SITL verification.** The logic is unit tested on the host
  only. The mode has not been built with waf, flown in SITL, or run on a
  vehicle. The first real test must be SITL with a rangefinder.
- **Waypoint driving depends on the vehicle's position controller.** The
  mode drives `AC_WPNav` exactly the way AUTO and GUIDED do
  (`set_wp_destination_NEU_cm` / `update_wpnav` /
  `reached_wp_destination`), but survey speed, waypoint radius and position
  accuracy are set by the existing WPNAV parameters.
- **Altitude hold needs a healthy downward rangefinder.** Without it the
  mode refuses to start; if the sensor is lost mid-mission the vehicle holds
  position and depth instead of continuing the survey.
- **Corridor geometry is fixed defaults for now** (50 m x 10 m, 2 m lanes,
  along the entry heading). There is no way to set the pipeline endpoints
  from the GCS yet.
- **Photo spacing is distance along the lane as flown**, measured from
  position estimates, not from a DVL or a camera trigger distance.
