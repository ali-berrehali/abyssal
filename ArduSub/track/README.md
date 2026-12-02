# Abyssal Track Mode

Track mode follows an underwater target at a fixed standoff distance while
avoiding obstacles with a forward sonar. It is built on Depth Hold
(`ModeAlthold`): depth is held automatically and heading is held to the
heading at mode entry.

## What it does

- **Target tracking.** A target fix (range in meters, bearing in degrees
  relative to vehicle heading) is converted to a relative NE position. The
  mode drives toward the target when it is farther than the standoff
  distance, backs away when it is closer, and holds still inside a deadband
  around the standoff. Speed is proportional to the range error and clamped
  to a maximum.
- **Sonar obstacle avoidance.** Forward sonar sector distances are checked
  every tick. Inside the caution distance the velocity component driving
  toward the obstacle is scaled down and a push away from the obstacle is
  added. Inside the critical distance the vehicle stops (zero horizontal
  velocity) and a `blocked` flag is raised. The closest sector wins.
- **Depth.** Depth is held at the entry depth by the same depth controller
  `ModeAlthold` uses, except while surfacing on failsafe.

## State machine and failsafe

```
TRACKING -- target lost --> HOLD -- grace timeout --> SURFACE (latched)
   |                          |
   +-- sonar lost beyond timeout --+
```

- **TRACKING** -- target fix and sonar data are fresh; the vehicle follows
  the target.
- **HOLD** -- the target fix went stale. The vehicle holds position and depth
  for a short grace period (default 3 s). If a fresh fix arrives in time,
  tracking resumes.
- **SURFACE** -- the target stayed lost past the grace period, or sonar data
  was lost beyond its timeout (default 2 s). The vehicle stops horizontal
  motion and ascends at a controlled climb rate, then hands over to Depth
  Hold at the surface. SURFACE is latched until the mode is re-entered.

Losing the target never commands motion toward the last known position:
HOLD and SURFACE both command zero horizontal velocity. Entering the mode
with no target fix at all also ends in HOLD then SURFACE after the grace
period, so feed a fix before or shortly after entering the mode.

Default timeouts live in `track_logic::FailsafeConfig` (target fresh 500 ms,
HOLD grace 3000 ms, sonar timeout 2000 ms).

## Target input

There is no MAVLink message for a target fix yet. The feed is setter-based:

- `ModeTrack::set_target_fix(range_m, bearing_deg, timestamp_ms)` -- call
  from a GCS/MAVLink handler or Lua script. Fixes with a bad range
  (0.1-200 m) or older than 1 s are rejected.
- `ModeTrack::set_forward_sonar(sectors, count, timestamp_ms)` -- forward
  sonar sectors (distance in meters, bearing relative to vehicle heading).
  Used only when no AP_Proximity data is available.

Sonar data is read automatically from `AP_Proximity` when a proximity
sensor is configured (`g2.proximity.get_horizontal_distances`). Only the
forward arc is used (MAV_SENSOR_ORIENTATION 0 = forward, 1 = forward-right
at 45 deg, 7 = forward-left at 45 deg). A valid proximity reading replaces
the setter-fed sectors.

## Parameters

- `TRACK_DIST_M` -- standoff distance from the target in meters,
  registered in `Parameters.h` / `Parameters.cpp` (index 256) and wired
  into `mode_track.cpp` (default 3.0 m). Other tuning constants in
  `mode_track.h`: `TRACK_DEADBAND_M` (0.5 m), `TRACK_MAX_SPEED_MS`
  (1.0 m/s), `TRACK_CAUTION_M` (2.0 m), `TRACK_CRITICAL_M` (0.75 m).

## Files

- `ArduSub/track_logic.h` -- pure logic, no vehicle-framework includes: target
  geometry, standoff controller, sonar avoidance, failsafe state machine.
- `ArduSub/mode_track.h` / `ArduSub/mode_track.cpp` -- `ModeTrack` flight
  mode (`Mode::Number::TRACK`, name "Track", name4 "TRCK").
- `ArduSub/tests/track_logic_test.cpp` -- standalone harness, no gtest:
  `g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/track_logic_test.cpp
  -o /tmp/track_logic_test && /tmp/track_logic_test` -- 40/40 tests pass.
- `ArduSub/track/README.md` -- this file.

## Integration (done)

- `TRACK = 23` added to `Mode::Number` in `ArduSub/mode.h`,
  `mode_track` member in `Sub` (`Sub.h`), `TRACK` case in
  `Sub::mode_from_mode_num()` (`ArduSub/mode.cpp`),
  `friend class ModeTrack;` in `Sub.h`, and `TRACK_DIST_M` registered
  and wired into `mode_track.cpp`.
- Once friended, `init()` can use `sub.position_ok()` instead of
  `ahrs.get_location()`, and `drive_horizontal()` can call
  `sub.translate_pos_control_rp()` instead of the inlined conversion.
- Feed `set_target_fix()` from a real target sensor (acoustic positioning,
  vision, or GCS) -- tracking quality depends entirely on that sensor and on
  the sonar. Heading is currently held, not steered toward the target.

## Honest limits

- No hardware or SITL verification has been done here: the logic is unit
  tested standalone (40/40), but the mode itself has not been built with
  waf or flown. The velocity-control calls follow the patterns verified in
  `mode_poshold.cpp` / `mode_guided.cpp` / `mode_surface.cpp`, and every
  vehicle API used was checked against the source in this tree.
- Tracking quality depends on the real target sensor (update rate, noise,
  dropouts) and on the forward sonar actually covering the direction of
  travel. A single-beam sonar sees only a narrow cone.
- The mode does not steer heading toward the target and does not avoid
  obstacles outside the forward arc.
