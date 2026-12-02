// inspect_logic_test.cpp
//
// Standalone unit test harness for inspect_logic.h. No gtest dependency,
// no vehicle-framework headers. Build and run with:
//
//   g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/inspect_logic_test.cpp -o /tmp/inspect_logic_test
//   /tmp/inspect_logic_test
//
// Prints PASS/FAIL per test plus a summary line, exits non-zero on failure.

#include "inspect_logic.h"

#include <cmath>
#include <cstdio>

namespace {

int tests_run = 0;
int tests_passed = 0;

void check(bool condition, const char *name)
{
    tests_run++;
    if (condition) {
        tests_passed++;
        std::printf("PASS: %s\n", name);
    } else {
        std::printf("FAIL: %s\n", name);
    }
}

bool near(float a, float b, float eps = 1e-4f)
{
    return std::fabs(a - b) <= eps;
}

// ---------------------------------------------------------------- grid ---

void test_grid()
{
    // Corridor 20 m long (north), 10 m wide, 2 m lane spacing.
    inspect::CorridorConfig config;
    config.start = {0.0f, 0.0f};
    config.end = {20.0f, 0.0f};
    config.width_m = 10.0f;
    config.lane_spacing_m = 2.0f;
    inspect::CorridorGrid grid(config);

    // 6 lanes across 10 m at 2 m spacing, 2 waypoints per lane.
    check(grid.lane_count() == 6, "grid: lane count is 6 for 10 m width at 2 m spacing");
    check(grid.waypoint_count() == 12, "grid: waypoint count is 12 (2 per lane)");

    // Lane 0 sits on the -5 m edge and runs start -> end.
    const inspect::PointNE wp0 = grid.waypoint(0);
    const inspect::PointNE wp1 = grid.waypoint(1);
    check(near(wp0.north_m, 0.0f) && near(wp0.east_m, -5.0f), "grid: first waypoint is lane 0 start edge (0, -5)");
    check(near(wp1.north_m, 20.0f) && near(wp1.east_m, -5.0f), "grid: second waypoint is lane 0 far edge (20, -5)");

    // Lane 1 runs the opposite way (boustrophedon): its first waypoint is
    // on the far side.
    const inspect::PointNE wp2 = grid.waypoint(2);
    const inspect::PointNE wp3 = grid.waypoint(3);
    check(near(wp2.north_m, 20.0f) && near(wp2.east_m, -3.0f), "grid: lane 1 starts on far side (20, -3)");
    check(near(wp3.north_m, 0.0f) && near(wp3.east_m, -3.0f), "grid: lane 1 ends on near side (0, -3)");

    // Coverage: waypoints span the full corridor width, edge to edge.
    float min_east = 1e9f;
    float max_east = -1e9f;
    for (uint16_t i = 0; i < grid.waypoint_count(); i++) {
        const inspect::PointNE wp = grid.waypoint(i);
        if (wp.east_m < min_east) {
            min_east = wp.east_m;
        }
        if (wp.east_m > max_east) {
            max_east = wp.east_m;
        }
    }
    check(near(min_east, -5.0f) && near(max_east, 5.0f), "grid: waypoints cover full corridor width (-5 to +5 m)");

    // A corridor narrower than the lane spacing still yields one lane.
    inspect::CorridorConfig narrow;
    narrow.start = {0.0f, 0.0f};
    narrow.end = {10.0f, 0.0f};
    narrow.width_m = 1.0f;
    narrow.lane_spacing_m = 2.0f;
    inspect::CorridorGrid narrow_grid(narrow);
    check(narrow_grid.lane_count() == 1 && narrow_grid.waypoint_count() == 2,
          "grid: narrow corridor yields a single lane");

    // A diagonal corridor keeps the lane length equal to the pipeline length.
    inspect::CorridorConfig diagonal;
    diagonal.start = {0.0f, 0.0f};
    diagonal.end = {10.0f, 10.0f};
    diagonal.width_m = 4.0f;
    diagonal.lane_spacing_m = 2.0f;
    inspect::CorridorGrid diag_grid(diagonal);
    const inspect::PointNE d0 = diag_grid.waypoint(0);
    const inspect::PointNE d1 = diag_grid.waypoint(1);
    const float lane_len = std::sqrt((d1.north_m - d0.north_m) * (d1.north_m - d0.north_m) +
                                     (d1.east_m - d0.east_m) * (d1.east_m - d0.east_m));
    check(near(lane_len, std::sqrt(200.0f), 1e-3f), "grid: diagonal lane length equals pipeline length");
}

// ------------------------------------------------------- state machine ---

void test_state_machine()
{
    inspect::MissionStateMachine sm;
    check(sm.state() == inspect::State::IDLE, "state: starts in IDLE");

    check(sm.start(), "state: start() succeeds from IDLE");
    check(sm.state() == inspect::State::TRANSIT, "state: IDLE -> TRANSIT on start");
    check(!sm.start(), "state: start() fails when already running");

    inspect::StateInputs inputs;
    inputs.waypoint_reached = true;
    sm.update(inputs);
    check(sm.state() == inspect::State::SURVEY, "state: TRANSIT -> SURVEY on waypoint reached");

    // Sensor loss holds position, recovery resumes the survey.
    inputs.waypoint_reached = false;
    inputs.sensor_healthy = false;
    sm.update(inputs);
    check(sm.state() == inspect::State::HOLD, "state: SURVEY -> HOLD on sensor loss");

    inputs.sensor_healthy = true;
    sm.update(inputs);
    check(sm.state() == inspect::State::SURVEY, "state: HOLD -> SURVEY on sensor recovery");

    // Sensor loss during transit holds, then resumes transit.
    inspect::MissionStateMachine sm2;
    sm2.start();
    inputs.sensor_healthy = false;
    inputs.waypoint_reached = false;
    sm2.update(inputs);
    check(sm2.state() == inspect::State::HOLD, "state: TRANSIT -> HOLD on sensor loss");
    inputs.sensor_healthy = true;
    sm2.update(inputs);
    check(sm2.state() == inspect::State::TRANSIT, "state: HOLD -> TRANSIT on sensor recovery");

    // Survey completion returns home, arrival finishes the mission.
    inputs.survey_complete = true;
    inputs.sensor_healthy = true;
    sm.update(inputs);
    check(sm.state() == inspect::State::RETURN, "state: SURVEY -> RETURN on survey complete");

    inputs.survey_complete = false;
    inputs.waypoint_reached = true;
    sm.update(inputs);
    check(sm.state() == inspect::State::DONE, "state: RETURN -> DONE on start point reached");

    // Abort from survey returns home.
    inspect::MissionStateMachine sm3;
    sm3.start();
    inputs.waypoint_reached = true;
    inputs.survey_complete = false;
    sm3.update(inputs);
    check(sm3.state() == inspect::State::SURVEY, "state: abort test setup reaches SURVEY");
    inputs.waypoint_reached = false;
    inputs.abort = true;
    sm3.update(inputs);
    check(sm3.state() == inspect::State::RETURN, "state: SURVEY -> RETURN on abort");

    // Abort from hold also returns home.
    inspect::MissionStateMachine sm4;
    sm4.start();
    inputs.abort = false;
    inputs.sensor_healthy = false;
    sm4.update(inputs);
    check(sm4.state() == inspect::State::HOLD, "state: abort test setup reaches HOLD");
    inputs.abort = true;
    sm4.update(inputs);
    check(sm4.state() == inspect::State::RETURN, "state: HOLD -> RETURN on abort");

    // Abort from IDLE is a no-op.
    inspect::MissionStateMachine sm5;
    sm5.abort();
    check(sm5.state() == inspect::State::IDLE, "state: abort from IDLE is a no-op");
}

// ------------------------------------------------- altitude controller ---

void test_altitude_controller()
{
    inspect::AltitudeController ctrl;
    ctrl.kp = 0.5f;
    ctrl.max_climb_ms = 0.5f;
    ctrl.max_sink_ms = 0.5f;

    // Below target: ascend (positive velocity).
    check(ctrl.compute(1.0f, 2.0f) > 0.0f, "altitude: below target commands ascent");
    check(near(ctrl.compute(1.0f, 2.0f), 0.5f), "altitude: 1 m error at kp 0.5 gives 0.5 m/s");

    // Above target: descend (negative velocity).
    check(ctrl.compute(3.0f, 2.0f) < 0.0f, "altitude: above target commands descent");
    check(near(ctrl.compute(3.0f, 2.0f), -0.5f), "altitude: -1 m error at kp 0.5 gives -0.5 m/s");

    // On target: no velocity command.
    check(near(ctrl.compute(2.0f, 2.0f), 0.0f), "altitude: zero error gives zero velocity");

    // Large errors clamp to the configured limits.
    check(near(ctrl.compute(0.0f, 10.0f), 0.5f), "altitude: large positive error clamps to max climb");
    check(near(ctrl.compute(10.0f, 0.0f), -0.5f), "altitude: large negative error clamps to max sink");
}

// ------------------------------------------------------ photo trigger ---

void test_photo_trigger()
{
    inspect::PhotoTrigger trigger(5.0f);

    check(trigger.distance_to_next_m() == 5.0f, "photo: distance to next trigger starts at spacing");

    // No trigger before the spacing is covered.
    check(!trigger.update(2.0f), "photo: no trigger at 2 m with 5 m spacing");
    check(near(trigger.distance_to_next_m(), 3.0f), "photo: distance to next trigger shrinks as distance grows");

    // Trigger exactly at the spacing.
    check(trigger.update(5.0f), "photo: trigger fires at 5 m");
    check(trigger.trigger_count() == 1, "photo: trigger count is 1 after first capture");
    check(near(trigger.distance_to_next_m(), 5.0f), "photo: next trigger is a full spacing after a capture");

    // Second capture after another full spacing.
    check(!trigger.update(9.9f), "photo: no trigger at 9.9 m");
    check(trigger.update(10.0f), "photo: trigger fires at 10 m");
    check(trigger.trigger_count() == 2, "photo: trigger count is 2 after second capture");

    // A non-positive spacing never triggers.
    inspect::PhotoTrigger disabled(0.0f);
    check(!disabled.update(100.0f), "photo: zero spacing never triggers");

    // Reset restarts the spacing from zero.
    trigger.reset();
    check(trigger.trigger_count() == 0, "photo: reset clears the trigger count");
    check(!trigger.update(4.9f), "photo: no trigger at 4.9 m after reset");
    check(trigger.update(5.0f), "photo: trigger fires at 5 m after reset");
}

} // namespace

int main()
{
    test_grid();
    test_state_machine();
    test_altitude_controller();
    test_photo_trigger();

    std::printf("%d/%d tests passed\n", tests_passed, tests_run);
    return tests_passed == tests_run ? 0 : 1;
}
