// Standalone test harness for ArduSub/track_logic.h.
// No gtest dependency. Build and run with:
//   g++ -std=c++17 -Wall -Wextra -I ArduSub tests/track_logic_test.cpp -o /tmp/track_logic_test && /tmp/track_logic_test
// Prints PASS/FAIL per test plus a summary line, exits non-zero on failure.

#include "track_logic.h"

#include <cstdio>

using namespace track_logic;

static int passed = 0;
static int failed = 0;

static bool near(float a, float b, float eps = 1e-4f)
{
    return fabsf(a - b) <= eps;
}

static void check(bool ok, const char *name)
{
    if (ok) {
        passed++;
        printf("PASS: %s\n", name);
    } else {
        failed++;
        printf("FAIL: %s\n", name);
    }
}

// (a) range/bearing to NE conversion
static void test_range_bearing()
{
    // heading north, target straight ahead at 10 m -> 10 m north
    Vec2 p = range_bearing_to_ne(10.0f, 0.0f, 0.0f);
    check(near(p.x, 10.0f) && near(p.y, 0.0f), "range/bearing: ahead, heading north");

    // heading north, target 90 deg right (east) at 10 m -> 10 m east
    p = range_bearing_to_ne(10.0f, 90.0f, 0.0f);
    check(near(p.x, 0.0f) && near(p.y, 10.0f), "range/bearing: right, heading north");

    // heading east (90), target straight ahead at 5 m -> 5 m east
    p = range_bearing_to_ne(5.0f, 0.0f, 90.0f);
    check(near(p.x, 0.0f) && near(p.y, 5.0f), "range/bearing: ahead, heading east");

    // heading north, target behind at 4 m -> 4 m south
    p = range_bearing_to_ne(4.0f, 180.0f, 0.0f);
    check(near(p.x, -4.0f) && near(p.y, 0.0f), "range/bearing: behind, heading north");

    // 45 deg bearing at sqrt(2)*10 m -> 10 m north, 10 m east
    p = range_bearing_to_ne(14.1421356f, 45.0f, 0.0f);
    check(near(p.x, 10.0f, 1e-3f) && near(p.y, 10.0f, 1e-3f), "range/bearing: 45 deg diagonal");

    // zero/negative range gives zero position, never NaN
    p = range_bearing_to_ne(0.0f, 30.0f, 0.0f);
    check(p.x == 0.0f && p.y == 0.0f, "range/bearing: zero range is zero");
    p = range_bearing_to_ne(-5.0f, 30.0f, 0.0f);
    check(p.x == 0.0f && p.y == 0.0f, "range/bearing: negative range is zero");
}

// (b) standoff controller
static void test_standoff()
{
    StandoffConfig cfg{3.0f, 0.5f, 1.0f, 0.5f};

    // target 10 m north, standoff 3 m: approach north, error 7 m * 0.5 = 3.5 clamped to 1 m/s
    Vec2 v = standoff_velocity(Vec2{10.0f, 0.0f}, cfg);
    check(near(v.x, 1.0f) && near(v.y, 0.0f), "standoff: approach, speed clamped to max");

    // target 4 m north: error 1 m * 0.5 = 0.5 m/s approach
    v = standoff_velocity(Vec2{4.0f, 0.0f}, cfg);
    check(near(v.x, 0.5f) && near(v.y, 0.0f), "standoff: approach, proportional speed");

    // target 3.2 m north: inside deadband (error 0.2 < 0.5), hold still
    v = standoff_velocity(Vec2{3.2f, 0.0f}, cfg);
    check(v.x == 0.0f && v.y == 0.0f, "standoff: hold inside deadband");

    // target 2.8 m north: inside deadband on the close side, hold still
    v = standoff_velocity(Vec2{2.8f, 0.0f}, cfg);
    check(v.x == 0.0f && v.y == 0.0f, "standoff: hold inside deadband (close side)");

    // target 1 m north: too close, back off south at (2 m * 0.5) = 1 m/s
    v = standoff_velocity(Vec2{1.0f, 0.0f}, cfg);
    check(near(v.x, -1.0f) && near(v.y, 0.0f), "standoff: back off when too close");

    // target 2 m east: back off west, proportional (1 m * 0.5) = 0.5 m/s
    v = standoff_velocity(Vec2{0.0f, 2.0f}, cfg);
    check(near(v.x, 0.0f) && near(v.y, -0.5f), "standoff: back off east target to the west");

    // target at the vehicle: zero, never NaN
    v = standoff_velocity(Vec2{0.0f, 0.0f}, cfg);
    check(v.x == 0.0f && v.y == 0.0f, "standoff: zero range is zero velocity");
}

// (c) sonar obstacle avoidance
static void test_avoidance()
{
    const float caution = 2.0f;
    const float critical = 0.75f;
    const float max_avoid = 1.0f;

    // clear sector (5 m, beyond caution): velocity unchanged, not blocked
    AvoidanceResult r = avoidance_correction(Vec2{1.0f, 0.0f}, 0.0f, 5.0f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, 1.0f) && near(r.velocity_ne.y, 0.0f) && !r.blocked && near(r.forward_scale, 1.0f),
          "avoidance: clear sector allows motion");

    // obstacle at critical distance (0.5 m): stopped, blocked
    r = avoidance_correction(Vec2{1.0f, 0.0f}, 0.0f, 0.5f, caution, critical, max_avoid);
    check(r.velocity_ne.x == 0.0f && r.velocity_ne.y == 0.0f && r.blocked && near(r.forward_scale, 0.0f),
          "avoidance: critical distance stops, blocked");

    // obstacle at caution boundary (2.0 m): no correction yet
    r = avoidance_correction(Vec2{1.0f, 0.0f}, 0.0f, 2.0f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, 1.0f) && !r.blocked, "avoidance: at caution boundary, unchanged");

    // obstacle inside caution (1.375 m, halfway): forward speed halved, pushed away
    // scale = (1.375 - 0.75) / (2.0 - 0.75) = 0.5; approach 1.0 cut by (1 - 0.5) -> 0.5
    // push away = (1 - 0.5) * 1.0 * 0.5 = 0.25 south -> 0.5 - 0.25 = 0.25 north
    r = avoidance_correction(Vec2{1.0f, 0.0f}, 0.0f, 1.375f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, 0.25f) && near(r.velocity_ne.y, 0.0f) && !r.blocked && near(r.forward_scale, 0.5f),
          "avoidance: caution slows forward motion and steers away");

    // obstacle to the east, moving east: eastward component reduced, pushed west
    r = avoidance_correction(Vec2{0.0f, 1.0f}, 90.0f, 1.375f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, 0.0f) && near(r.velocity_ne.y, 0.25f) && !r.blocked,
          "avoidance: obstacle to the east slows eastward motion");

    // obstacle ahead but moving away from it (south): velocity kept, only push added
    r = avoidance_correction(Vec2{-1.0f, 0.0f}, 0.0f, 1.375f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, -1.25f) && !r.blocked, "avoidance: moving away is not slowed");

    // invalid distance (0): treated as no data, velocity unchanged
    r = avoidance_correction(Vec2{1.0f, 0.0f}, 0.0f, 0.0f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, 1.0f) && !r.blocked, "avoidance: invalid distance is ignored");

    // sector array: closest sector wins (0.6 m ahead beats 1.5 m right)
    SonarSector sectors[3] = {{1.5f, 90.0f}, {0.6f, 0.0f}, {3.0f, -45.0f}};
    r = avoidance_from_sectors(Vec2{1.0f, 0.0f}, sectors, 3, 0.0f, caution, critical, max_avoid);
    check(r.blocked && r.velocity_ne.x == 0.0f, "avoidance: closest sector wins (critical ahead)");

    // sector array with no valid distances: velocity unchanged
    SonarSector empty[2] = {{0.0f, 0.0f}, {0.0f, 90.0f}};
    r = avoidance_from_sectors(Vec2{1.0f, 0.0f}, empty, 2, 0.0f, caution, critical, max_avoid);
    check(near(r.velocity_ne.x, 1.0f) && !r.blocked, "avoidance: no valid sectors allows motion");

    // sector bearing is relative to heading: heading east, sector ahead (0 deg
    // relative) is an obstacle to the east in the NE frame
    SonarSector fwd[1] = {{0.5f, 0.0f}};
    r = avoidance_from_sectors(Vec2{0.0f, 1.0f}, fwd, 1, 90.0f, caution, critical, max_avoid);
    check(r.blocked, "avoidance: sector bearing rotates with heading");
}

// (d) failsafe state machine
static void test_failsafe()
{
    FailsafeConfig cfg{500, 3000, 2000};
    TrackFailsafe fs(cfg);

    // fresh target + fresh sonar: TRACKING
    fs.update(100, 100, 1000);
    check(fs.state() == TrackState::TRACKING, "failsafe: fresh data tracks");

    // target lost (age 1000 > fresh 500): HOLD
    fs.update(1000, 100, 2000);
    check(fs.state() == TrackState::HOLD, "failsafe: target loss goes to HOLD");

    // still lost but inside grace (started at 2000, now 4000 < 2000 + 3000): HOLD
    fs.update(3000, 100, 4000);
    check(fs.state() == TrackState::HOLD, "failsafe: HOLD inside grace period");

    // still lost past timeout (5000 >= 2000 + 3000): SURFACE
    fs.update(4000, 100, 5000);
    check(fs.state() == TrackState::SURFACE, "failsafe: target loss timeout goes to SURFACE");

    // SURFACE is latched: fresh data does not bring it back
    fs.update(100, 100, 6000);
    check(fs.state() == TrackState::SURFACE, "failsafe: SURFACE is latched");

    // recovery within grace goes back to TRACKING
    fs.reset();
    fs.update(100, 100, 1000);
    fs.update(1000, 100, 2000);
    check(fs.state() == TrackState::HOLD, "failsafe: HOLD again after reset");
    fs.update(100, 100, 2500);
    check(fs.state() == TrackState::TRACKING, "failsafe: recovery within grace returns to TRACKING");

    // sonar loss beyond timeout surfaces directly from TRACKING
    fs.reset();
    fs.update(100, 100, 1000);
    fs.update(100, 2500, 2000);
    check(fs.state() == TrackState::SURFACE, "failsafe: sonar loss goes to SURFACE");

    // sonar loss also surfaces from HOLD
    fs.reset();
    fs.update(100, 100, 1000);
    fs.update(1000, 100, 2000);
    check(fs.state() == TrackState::HOLD, "failsafe: HOLD before sonar loss");
    fs.update(1000, 2500, 3000);
    check(fs.state() == TrackState::SURFACE, "failsafe: sonar loss from HOLD goes to SURFACE");

    // sonar age exactly at timeout is still OK
    fs.reset();
    fs.update(100, 2000, 1000);
    check(fs.state() == TrackState::TRACKING, "failsafe: sonar age at timeout is still fresh");

    // no target fix ever (age UINT32_MAX): HOLD then SURFACE after grace
    fs.reset();
    fs.update(UINT32_MAX, 100, 1000);
    check(fs.state() == TrackState::HOLD, "failsafe: never had a target goes to HOLD");
    fs.update(UINT32_MAX, 100, 5000);
    check(fs.state() == TrackState::SURFACE, "failsafe: never had a target surfaces after grace");
}

// command_velocity: only TRACKING moves
static void test_command_velocity()
{
    Vec2 v = command_velocity(TrackState::TRACKING, Vec2{1.0f, 0.5f});
    check(near(v.x, 1.0f) && near(v.y, 0.5f), "command: TRACKING passes velocity through");
    v = command_velocity(TrackState::HOLD, Vec2{1.0f, 0.5f});
    check(v.x == 0.0f && v.y == 0.0f, "command: HOLD commands zero velocity");
    v = command_velocity(TrackState::SURFACE, Vec2{1.0f, 0.5f});
    check(v.x == 0.0f && v.y == 0.0f, "command: SURFACE commands zero velocity");
}

int main()
{
    test_range_bearing();
    test_standoff();
    test_avoidance();
    test_failsafe();
    test_command_velocity();

    printf("%d/%d tests passed\n", passed, passed + failed);
    return failed == 0 ? 0 : 1;
}
