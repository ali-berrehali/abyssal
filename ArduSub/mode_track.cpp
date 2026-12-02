// Track mode for ArduSub: follow an underwater target while avoiding
// obstacles with a forward sonar. See mode_track.h and track/README.md.
//
// Mode::Number::TRACK (= 23) is registered in mode.h, the mode_track member
// lives in Sub.h, and the TRACK_DIST_M parameter holds the standoff
// distance. This file deliberately avoids private Sub members
// (sub.position_ok, sub.translate_pos_control_rp, sub.wp_nav, sub.ap)
// because ModeTrack was written before it was friended; it uses only public
// APIs plus the protected Mode members. Now that ModeTrack is a friend of
// Sub, init() can use sub.position_ok() and drive_horizontal() can call
// sub.translate_pos_control_rp() directly.

#include "Sub.h"
#include "mode_track.h"

ModeTrack::ModeTrack() :
    failsafe(),
    last_reported_state(track_logic::TrackState::TRACKING),
    last_blocked(false),
    target_fix_valid(false),
    target_range_m(0.0f),
    target_bearing_deg(0.0f),
    target_fix_timestamp_ms(0),
    sonar_sector_count(0),
    sonar_last_update_ms(0)
{ }

bool ModeTrack::init(bool ignore_checks)
{
    if (!ModeAlthold::init(ignore_checks)) {
        return false;
    }

    // position estimate required for tracking. ahrs.get_location is the
    // public equivalent of sub.position_ok() until ModeTrack is friended.
    if (!ignore_checks) {
        Location loc;
        if (!ahrs.get_location(loc)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Track: no position estimate");
            return false;
        }
    }

    // initialize horizontal speeds and acceleration
    position_control->NE_set_max_speed_accel_cm(g.pilot_speed_cms, g.pilot_accel_z_cmss);
    position_control->NE_set_correction_speed_accel_cm(g.pilot_speed_cms, g.pilot_accel_z_cmss);

    // initialise position and desired velocity
    position_control->NE_init_controller_stopping_point();

    failsafe.reset();
    last_reported_state = track_logic::TrackState::TRACKING;
    last_blocked = false;
    target_fix_valid = false;
    sonar_sector_count = 0;
    sonar_last_update_ms = AP_HAL::millis();

#if HAL_PROXIMITY_ENABLED
    if (g2.proximity.get_status() != AP_Proximity::Status::Good) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Track: no proximity data, sonar feed required");
    }
#endif

    return true;
}

// track_run - runs the Track controller
// should be called at 100hz or more
void ModeTrack::run()
{
    // attitude and heading hold (also handles the disarmed case)
    run_pre();

    const uint32_t tnow = AP_HAL::millis();

    if (!motors.armed()) {
        position_control->NE_init_controller_stopping_point();
        failsafe.reset();
        return;
    }

    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    update_sonar_from_proximity();

    const uint32_t target_age_ms = target_fix_valid ? (tnow - target_fix_timestamp_ms) : UINT32_MAX;
    const uint32_t sonar_age_ms = tnow - sonar_last_update_ms;

    failsafe.update(target_age_ms, sonar_age_ms, tnow);
    report_state_change();

    switch (failsafe.state()) {
    case track_logic::TrackState::SURFACE:
        // stop horizontal motion and ascend in a controlled way
        drive_horizontal(track_logic::Vec2{0.0f, 0.0f});
        ascend_to_surface();
        break;
    case track_logic::TrackState::HOLD:
        // hold position and depth while waiting for the target to reappear
        drive_horizontal(track_logic::Vec2{0.0f, 0.0f});
        control_depth();
        break;
    case track_logic::TrackState::TRACKING:
    default: {
        control_depth();

        const float heading_deg = degrees(ahrs.get_yaw_rad());
        const track_logic::Vec2 target_ne = track_logic::range_bearing_to_ne(target_range_m, target_bearing_deg, heading_deg);
        const track_logic::StandoffConfig standoff_cfg{g.track_dist_m, TRACK_DEADBAND_M, TRACK_MAX_SPEED_MS, TRACK_GAIN};
        const track_logic::Vec2 track_vel_ne = track_logic::standoff_velocity(target_ne, standoff_cfg);
        const track_logic::AvoidanceResult avoidance = track_logic::avoidance_from_sectors(track_vel_ne, sonar_sectors,
            sonar_sector_count, heading_deg, TRACK_CAUTION_M, TRACK_CRITICAL_M, TRACK_MAX_SPEED_MS);
        const track_logic::Vec2 vel_ne = track_logic::command_velocity(failsafe.state(), avoidance.velocity_ne);

        if (avoidance.blocked && !last_blocked) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Track: obstacle too close, stopped");
        }
        last_blocked = avoidance.blocked;

        drive_horizontal(vel_ne);
        break;
    }
    }
}

// Set the latest target fix. Returns false if the fix is rejected.
bool ModeTrack::set_target_fix(float range_m, float bearing_deg, uint32_t timestamp_ms)
{
    if (range_m < TRACK_MIN_RANGE_M || range_m > TRACK_MAX_RANGE_M) {
        return false;
    }
    // reject fixes that are already stale when they arrive
    if (AP_HAL::millis() - timestamp_ms > TRACK_FIX_MAX_AGE_MS) {
        return false;
    }
    target_range_m = range_m;
    target_bearing_deg = track_logic::wrap_180_deg(bearing_deg);
    target_fix_timestamp_ms = timestamp_ms;
    target_fix_valid = true;
    return true;
}

// Set forward sonar sector distances. Returns false if rejected.
bool ModeTrack::set_forward_sonar(const track_logic::SonarSector *sectors, uint8_t count, uint32_t timestamp_ms)
{
    if (sectors == nullptr || count == 0 || count > TRACK_MAX_SONAR_SECTORS) {
        return false;
    }
    if (AP_HAL::millis() - timestamp_ms > TRACK_FIX_MAX_AGE_MS) {
        return false;
    }
    for (uint8_t i = 0; i < count; i++) {
        if (sectors[i].distance_m <= 0.0f) {
            return false;
        }
        sonar_sectors[i] = sectors[i];
    }
    sonar_sector_count = count;
    sonar_last_update_ms = timestamp_ms;
    return true;
}

// Read forward sonar distances from AP_Proximity. Only the forward arc is
// used (MAV_SENSOR_ORIENTATION numbering: 0 = forward, 1 = 45 deg clockwise
// from forward, 7 = 45 deg counter-clockwise). A valid proximity reading
// replaces the setter-fed sectors; the setter feed is only used when no
// proximity data is available.
void ModeTrack::update_sonar_from_proximity()
{
#if HAL_PROXIMITY_ENABLED
    Proximity_Distance_Array prx_dist;
    if (!g2.proximity.get_horizontal_distances(prx_dist)) {
        return;
    }

    static constexpr uint8_t ORIENTATION_FORWARD = 0;
    static constexpr uint8_t ORIENTATION_FORWARD_RIGHT = 1;
    static constexpr uint8_t ORIENTATION_FORWARD_LEFT = 7;

    track_logic::SonarSector sectors[TRACK_MAX_SONAR_SECTORS];
    uint8_t count = 0;
    for (uint8_t i = 0; i < PROXIMITY_MAX_DIRECTION && count < TRACK_MAX_SONAR_SECTORS; i++) {
        if (!prx_dist.valid(i)) {
            continue;
        }
        float bearing_deg;
        switch (prx_dist.orientation[i]) {
        case ORIENTATION_FORWARD:
            bearing_deg = 0.0f;
            break;
        case ORIENTATION_FORWARD_RIGHT:
            bearing_deg = 45.0f;
            break;
        case ORIENTATION_FORWARD_LEFT:
            bearing_deg = -45.0f;
            break;
        default:
            continue;
        }
        sectors[count].distance_m = prx_dist.distance[i];
        sectors[count].bearing_deg = bearing_deg;
        count++;
    }
    if (count > 0) {
        for (uint8_t i = 0; i < count; i++) {
            sonar_sectors[i] = sectors[i];
        }
        sonar_sector_count = count;
        sonar_last_update_ms = AP_HAL::millis();
    }
#endif  // HAL_PROXIMITY_ENABLED
}

// Drive the vehicle at a horizontal velocity (NE, m/s) through the position
// controller, following the ModePoshold velocity-control pattern.
void ModeTrack::drive_horizontal(const track_logic::Vec2 &vel_ne_ms)
{
    if (!position_control->NE_is_active()) {
        // the xy controller timed out, re-initialize
        position_control->NE_init_controller_stopping_point();
    }

    position_control->NE_stop_pos_stabilisation();

    // velocity target in cm/s, earth frame (NE)
    Vector2f vel_ne_cms{vel_ne_ms.x * 100.0f, vel_ne_ms.y * 100.0f};
    position_control->input_vel_accel_NE_cm(vel_ne_cms, Vector2f{0.0f, 0.0f});

    // update the xy controller
    position_control->NE_update_controller();

    // convert the position controller roll/pitch outputs to forward/lateral
    // thrust. Same conversion as Sub::translate_pos_control_rp, inlined here
    // so this mode does not need friend access to Sub.
    const float angle_max_cd = attitude_control->lean_angle_max_cd();
    const float lateral_out = constrain_float(position_control->get_roll_cd() / angle_max_cd, -1.0f, 1.0f);
    const float forward_out = constrain_float(-position_control->get_pitch_cd() / angle_max_cd, -1.0f, 1.0f);

    motors.set_forward(forward_out);
    motors.set_lateral(lateral_out);
}

// Controlled ascent using the same depth-control path as ModeSurface, then
// hand over to depth hold once at the surface.
void ModeTrack::ascend_to_surface()
{
    const float climb_rate_cms = constrain_float((float)g.pilot_speed_up_cms, 1.0f, position_control->get_max_speed_up_cms());
    position_control->D_set_pos_target_from_climb_rate_cms(climb_rate_cms);
    position_control->D_update_controller();

    // at the surface when the depth estimate is at or above the surface depth
    if (position_control->get_pos_estimate_U_m() * 100.0f <= (float)g.surface_depth_cm) {
        set_mode(Mode::Number::ALT_HOLD, ModeReason::SURFACE_COMPLETE);
    }
}

// Send a GCS message once per failsafe state change.
void ModeTrack::report_state_change()
{
    const track_logic::TrackState state = failsafe.state();
    if (state == last_reported_state) {
        return;
    }
    last_reported_state = state;
    switch (state) {
    case track_logic::TrackState::HOLD:
        gcs().send_text(MAV_SEVERITY_WARNING, "Track: target lost, holding position");
        break;
    case track_logic::TrackState::SURFACE:
        gcs().send_text(MAV_SEVERITY_WARNING, "Track: target/sonar lost, surfacing");
        break;
    case track_logic::TrackState::TRACKING:
    default:
        gcs().send_text(MAV_SEVERITY_INFO, "Track: target reacquired");
        break;
    }
}
