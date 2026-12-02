#include "Sub.h"
#include "inspect_logic.h"

/*
 * INSPECT -- seabed / pipeline inspection mission.
 *
 * The vehicle flies a lawnmower grid over a pipeline corridor (see
 * inspect_logic.h), holding a fixed altitude above the seabed with the
 * downward rangefinder and taking a photo at regular intervals along each
 * survey lane. The pure mission logic lives in inspect_logic.h so it can be
 * unit tested on a host; this file only wires that logic to the vehicle.
 *
 * Mission settings come from the INSPECT_ALT_M, INSPECT_SPEED_M and
 * INSPECT_PHOTO_M parameters. The corridor starts at the position where
 * the mode was entered and runs along the heading at entry; corridor
 * geometry (length, width, lane spacing) is fixed below.
 */

// Fixed corridor geometry (length along the pipeline, width across it,
// spacing between survey lanes). Mission settings are parameters.
#define INSPECT_DEFAULT_LENGTH_M        50.0f   // corridor length along the pipeline, m
#define INSPECT_DEFAULT_WIDTH_M         10.0f   // corridor width across the pipeline, m
#define INSPECT_DEFAULT_LANE_SPACING_M  2.0f    // spacing between survey lanes, m

bool ModeInspect::init(bool ignore_checks)
{
    if (!ModeAlthold::init(ignore_checks)) {
        return false;
    }

    if (!sub.position_ok()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Inspect requires position");
        return false;
    }

    if (!ignore_checks && !sub.rangefinder_alt_ok()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Inspect requires rangefinder");
        return false;
    }

    // Remember where the mission started; RETURN flies back here.
    const Vector2f pos_ne_m = get_position_ne_m();
    mission_start_neu_cm = Vector3f(pos_ne_m.x * 100.0f,
                                     pos_ne_m.y * 100.0f,
                                     position_control->get_pos_estimate_U_m() * 100.0f);

    build_grid();

    state_machine = inspect::MissionStateMachine();
    state_machine.start();
    photo_trigger = inspect::PhotoTrigger(g.inspect_photo_m);
    altitude_controller = inspect::AltitudeController();

    current_waypoint = 0;
    survey_distance_m = 0.0f;
    last_position_ne_m = pos_ne_m;
    abort_requested = false;
    has_active_destination = false;

    // Initialise the waypoint controller and send it straight to the first
    // grid waypoint so TRANSIT starts from a clean state.
    sub.wp_nav.wp_and_spline_init_m();
    sub.wp_nav.set_speed_NE_cms(g.inspect_speed_m * 100.0f);
    const inspect::PointNE first_wp = grid.waypoint(0);
    const Vector3f first_wp_neu_cm(first_wp.north_m * 100.0f,
                                    first_wp.east_m * 100.0f,
                                    mission_start_neu_cm.z);
    sub.wp_nav.set_wp_destination_NEU_cm(first_wp_neu_cm, false);
    active_destination_neu_cm = first_wp_neu_cm;
    has_active_destination = true;

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Inspect: %u waypoints", grid.waypoint_count());
    return true;
}

// inspect_run - runs the inspection mission controller
// called at 100hz or more
void ModeInspect::run()
{
    // if not armed set throttle to zero and exit immediately
    if (!motors.armed()) {
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        // Sub vehicles do not stabilize roll/pitch/yaw when disarmed
        attitude_control->set_throttle_out(NEUTRAL_THROTTLE, true, g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        position_control->D_relax_controller(motors.get_throttle_hover());
        sub.wp_nav.wp_and_spline_init_m();
        has_active_destination = false;
        return;
    }

    // set motors to full range
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    const Vector2f pos_ne_m = get_position_ne_m();
    const bool sensor_healthy = sub.rangefinder_alt_ok();
    const bool waypoint_reached = sub.wp_nav.reached_wp_destination();

    // Advance along the grid when a survey waypoint is reached.
    bool survey_complete = false;
    if (state_machine.state() == inspect::State::SURVEY && waypoint_reached) {
        current_waypoint++;
        if (current_waypoint >= grid.waypoint_count()) {
            survey_complete = true;
        }
    }

    inspect::StateInputs inputs;
    inputs.waypoint_reached = waypoint_reached;
    inputs.sensor_healthy = sensor_healthy;
    inputs.abort = abort_requested;
    inputs.survey_complete = survey_complete;
    state_machine.update(inputs);

    switch (state_machine.state()) {
    case inspect::State::TRANSIT: {
        // Fly to the first grid waypoint.
        const inspect::PointNE wp = grid.waypoint(0);
        const Vector3f dest_neu_cm(wp.north_m * 100.0f,
                                    wp.east_m * 100.0f,
                                    mission_start_neu_cm.z);
        drive_to_waypoint(dest_neu_cm);
        break;
    }

    case inspect::State::SURVEY: {
        // Track distance travelled along the survey line and take a photo
        // at every configured spacing.
        survey_distance_m += (pos_ne_m - last_position_ne_m).length();
        if (photo_trigger.update(survey_distance_m)) {
            trigger_camera();
        }
        if (current_waypoint < grid.waypoint_count()) {
            const inspect::PointNE wp = grid.waypoint(current_waypoint);
            const Vector3f dest_neu_cm(wp.north_m * 100.0f,
                                        wp.east_m * 100.0f,
                                        mission_start_neu_cm.z);
            drive_to_waypoint(dest_neu_cm);
        }
        break;
    }

    case inspect::State::HOLD:
        // Sensor lost: hold position and depth until it recovers.
        hold_position();
        break;

    case inspect::State::RETURN:
        // Survey done or aborted: fly back to the mission start point.
        drive_to_waypoint(mission_start_neu_cm);
        break;

    case inspect::State::DONE:
    case inspect::State::IDLE:
    default:
        hold_position();
        break;
    }

    last_position_ne_m = pos_ne_m;
}

void ModeInspect::abort_mission()
{
    abort_requested = true;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Inspect aborted, returning to start");
}

// build_grid - build the survey grid from the current position and heading.
// The corridor starts where the mode was entered and runs along the heading
// at entry for INSPECT_DEFAULT_LENGTH_M.
void ModeInspect::build_grid()
{
    const Vector2f pos_ne_m = get_position_ne_m();
    const float heading_rad = ahrs.get_yaw_rad();

    inspect::CorridorConfig config;
    config.start.north_m = pos_ne_m.x;
    config.start.east_m = pos_ne_m.y;
    config.end.north_m = pos_ne_m.x + cosf(heading_rad) * INSPECT_DEFAULT_LENGTH_M;
    config.end.east_m = pos_ne_m.y + sinf(heading_rad) * INSPECT_DEFAULT_LENGTH_M;
    config.width_m = INSPECT_DEFAULT_WIDTH_M;
    config.lane_spacing_m = INSPECT_DEFAULT_LANE_SPACING_M;

    grid = inspect::CorridorGrid(config);
    grid_ready = grid.waypoint_count() > 0;
}

// drive_to_waypoint - fly towards a waypoint (NEU, cm) with the waypoint
// controller, holding altitude above the seabed with the rangefinder.
// Returns true when the waypoint controller reports arrival.
bool ModeInspect::drive_to_waypoint(const Vector3f &destination_neu_cm)
{
    // Only re-send the destination when it changes; re-sending every tick
    // would keep re-initialising the waypoint controller.
    if (!has_active_destination || active_destination_neu_cm != destination_neu_cm) {
        sub.wp_nav.set_wp_destination_NEU_cm(destination_neu_cm, false);
        active_destination_neu_cm = destination_neu_cm;
        has_active_destination = true;
    }

    // run waypoint controller (horizontal)
    sub.failsafe_terrain_set_status(sub.wp_nav.update_wpnav());

    float lateral_out, forward_out;
    sub.translate_wpnav_rp(lateral_out, forward_out);

    // Send to forward/lateral outputs
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // Hold altitude above the seabed. This overrides the vertical target set
    // by the waypoint controller above, so the vertical axis always follows
    // the rangefinder. With no healthy rangefinder reading the climb rate is
    // zero and the vehicle holds its current depth.
    float climb_rate_cms = 0.0f;
    if (sub.rangefinder_alt_ok()) {
        climb_rate_cms = altitude_controller.compute(sub.rangefinder_state.alt_m,
                                                     g.inspect_alt_m) * 100.0f;
    }
    position_control->D_set_pos_target_from_climb_rate_cms(climb_rate_cms);

    // WP_Nav has set the horizontal targets, the climb rate above sets the
    // vertical target; run the vertical position controller.
    position_control->D_update_controller();

    // get pilot desired lean angles
    float target_roll, target_pitch;
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_roll, target_pitch, attitude_control->lean_angle_max_cd());

    // pilot yaw rate input, heading otherwise held by the pilot
    const float target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());

    // call attitude controller
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, target_pitch, target_yaw_rate);

    return sub.wp_nav.reached_wp_destination();
}

// hold_position - hold the current horizontal position and depth.
void ModeInspect::hold_position()
{
    Vector3f stopping_point_neu_cm;
    sub.wp_nav.get_wp_stopping_point_NEU_cm(stopping_point_neu_cm);
    drive_to_waypoint(stopping_point_neu_cm);
}

// trigger_camera - take one photo with the configured camera.
// Returns true when at least one camera took a picture.
bool ModeInspect::trigger_camera()
{
#if AP_CAMERA_ENABLED
    if (sub.camera.take_picture()) {
        return true;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Inspect: camera trigger failed");
    return false;
#else
    return false;
#endif
}

// get_position_ne_m - current horizontal position in NE metres, from the
// position controller estimate.
Vector2f ModeInspect::get_position_ne_m() const
{
    return position_control->get_pos_estimate_NED_m().xy().tofloat();
}
