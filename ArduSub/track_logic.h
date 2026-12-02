// Pure target-tracking and sonar-avoidance logic for ArduSub Track mode.
//
// This header has no vehicle-framework dependencies so it can be compiled and unit
// tested standalone with g++. It only deals in plain values: ranges in
// meters, bearings in degrees, velocities in meters per second, time in
// milliseconds. The flight mode (mode_track.cpp) feeds it sensor data and
// turns its velocity commands into position-controller calls.
//
// Frames: positions and velocities are in the NE (north/east) frame unless a
// name says otherwise. Bearings are relative to the vehicle heading unless a
// name says otherwise.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace track_logic {

// 2D vector in the NE frame: x = north, y = east (meters or meters/second).
// Explicit constructors: the firmware builds as C++11, where a struct with
// default member initializers is not an aggregate, so brace initialization
// would not compile without them.
struct Vec2 {
    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}
    float x = 0.0f;
    float y = 0.0f;
};

inline float deg_to_rad(float deg)
{
    return deg * (3.14159265358979323846f / 180.0f);
}

inline float wrap_180_deg(float deg)
{
    deg = fmodf(deg + 180.0f, 360.0f);
    if (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg - 180.0f;
}

inline float clamp_float(float value, float low, float high)
{
    return std::max(low, std::min(value, high));
}

// Convert a target range/bearing (relative to vehicle heading) into a
// relative NE position. heading_deg is the vehicle yaw, 0 = north.
inline Vec2 range_bearing_to_ne(float range_m, float bearing_deg, float heading_deg)
{
    if (range_m <= 0.0f) {
        return Vec2{0.0f, 0.0f};
    }
    const float total_rad = deg_to_rad(heading_deg + bearing_deg);
    return Vec2{range_m * cosf(total_rad), range_m * sinf(total_rad)};
}

// Standoff controller configuration. Explicit constructors: the firmware
// builds as C++11, where a struct with default member initializers is not
// an aggregate, so brace initialization would not compile without them.
struct StandoffConfig {
    StandoffConfig() = default;
    StandoffConfig(float standoff_m_, float deadband_m_, float max_speed_ms_, float gain_) :
        standoff_m(standoff_m_), deadband_m(deadband_m_), max_speed_ms(max_speed_ms_), gain(gain_) {}
    float standoff_m = 3.0f;    // distance to hold from the target (meters)
    float deadband_m = 0.5f;    // no motion while |range - standoff| is inside this (meters)
    float max_speed_ms = 1.0f;  // fastest allowed closing/opening speed (m/s)
    float gain = 0.5f;          // closing speed per meter of range error (1/s)
};

// Velocity command (NE, m/s) that holds the configured standoff distance
// from a target at target_ne (relative NE position, meters). Approaches when
// too far, backs off when too close, holds inside the deadband. The output
// speed is clamped to max_speed_ms.
inline Vec2 standoff_velocity(const Vec2 &target_ne, const StandoffConfig &cfg)
{
    const float distance_m = sqrtf(target_ne.x * target_ne.x + target_ne.y * target_ne.y);
    if (distance_m <= 0.0f) {
        return Vec2{0.0f, 0.0f};
    }
    const float error_m = distance_m - cfg.standoff_m;
    if (fabsf(error_m) <= cfg.deadband_m) {
        return Vec2{0.0f, 0.0f};
    }
    float speed_ms = clamp_float(fabsf(error_m) * cfg.gain, 0.0f, cfg.max_speed_ms);
    // positive error: approach the target; negative error: back away from it
    const float sign = (error_m > 0.0f) ? 1.0f : -1.0f;
    const float scale = speed_ms * sign / distance_m;
    return Vec2{target_ne.x * scale, target_ne.y * scale};
}

// One forward sonar sector: distance in meters, bearing in degrees relative
// to vehicle heading (0 = straight ahead).
struct SonarSector {
    SonarSector() = default;
    SonarSector(float distance_m_, float bearing_deg_) : distance_m(distance_m_), bearing_deg(bearing_deg_) {}
    float distance_m = 0.0f;
    float bearing_deg = 0.0f;
};

struct AvoidanceResult {
    AvoidanceResult() = default;
    AvoidanceResult(const Vec2 &velocity_ne_, bool blocked_, float forward_scale_) :
        velocity_ne(velocity_ne_), blocked(blocked_), forward_scale(forward_scale_) {}
    Vec2 velocity_ne;       // corrected velocity command (NE, m/s)
    bool blocked = false;   // true when an obstacle is inside the critical distance
    float forward_scale = 1.0f;  // 1 = clear, 0 = fully blocked
};

// Apply obstacle avoidance to a tracking velocity command. obstacle_bearing_ne_deg
// is the bearing of the closest obstacle in the NE frame. When the obstacle is
// inside the caution distance the component of velocity driving toward it is
// scaled down and a push away from the obstacle is added. When it is inside
// the critical distance the velocity is zeroed and blocked is set.
inline AvoidanceResult avoidance_correction(const Vec2 &track_vel_ne, float obstacle_bearing_ne_deg,
                                            float min_distance_m, float caution_m, float critical_m,
                                            float max_avoid_speed_ms)
{
    AvoidanceResult result{track_vel_ne, false, 1.0f};
    if (min_distance_m <= 0.0f || min_distance_m >= caution_m || caution_m <= critical_m) {
        return result;
    }
    const float scale = clamp_float((min_distance_m - critical_m) / (caution_m - critical_m), 0.0f, 1.0f);
    result.forward_scale = scale;
    if (min_distance_m <= critical_m) {
        result.velocity_ne = Vec2{0.0f, 0.0f};
        result.blocked = true;
        return result;
    }
    // unit vector toward the obstacle in the NE frame
    const float bearing_rad = deg_to_rad(obstacle_bearing_ne_deg);
    const Vec2 to_obstacle{cosf(bearing_rad), sinf(bearing_rad)};
    Vec2 vel = track_vel_ne;
    // remove the part of the velocity that drives toward the obstacle
    const float approach = vel.x * to_obstacle.x + vel.y * to_obstacle.y;
    if (approach > 0.0f) {
        vel.x -= to_obstacle.x * approach * (1.0f - scale);
        vel.y -= to_obstacle.y * approach * (1.0f - scale);
    }
    // steer away from the obstacle, stronger as it gets closer
    const float push_ms = (1.0f - scale) * max_avoid_speed_ms * 0.5f;
    vel.x -= to_obstacle.x * push_ms;
    vel.y -= to_obstacle.y * push_ms;
    result.velocity_ne = vel;
    return result;
}

// Pick the closest valid sector and apply avoidance_correction with its
// bearing (converted to the NE frame using heading_deg). Returns the input
// velocity unchanged when no sector has a valid distance.
inline AvoidanceResult avoidance_from_sectors(const Vec2 &track_vel_ne, const SonarSector *sectors, uint8_t count,
                                              float heading_deg, float caution_m, float critical_m,
                                              float max_avoid_speed_ms)
{
    const SonarSector *closest = nullptr;
    for (uint8_t i = 0; i < count; i++) {
        if (sectors[i].distance_m <= 0.0f) {
            continue;
        }
        if (closest == nullptr || sectors[i].distance_m < closest->distance_m) {
            closest = &sectors[i];
        }
    }
    if (closest == nullptr) {
        return AvoidanceResult{track_vel_ne, false, 1.0f};
    }
    return avoidance_correction(track_vel_ne, heading_deg + closest->bearing_deg,
                                closest->distance_m, caution_m, critical_m, max_avoid_speed_ms);
}

// Failsafe state machine for Track mode.
enum class TrackState : uint8_t {
    TRACKING,  // target fresh, following it
    HOLD,      // target lost, holding position for a short grace period
    SURFACE,   // target lost beyond timeout, or sonar data lost beyond timeout
};

struct FailsafeConfig {
    FailsafeConfig() = default;
    FailsafeConfig(uint32_t target_fresh_ms_, uint32_t target_hold_timeout_ms_, uint32_t sonar_timeout_ms_) :
        target_fresh_ms(target_fresh_ms_), target_hold_timeout_ms(target_hold_timeout_ms_),
        sonar_timeout_ms(sonar_timeout_ms_) {}
    uint32_t target_fresh_ms = 500;        // a fix is fresh within this age
    uint32_t target_hold_timeout_ms = 3000;  // HOLD grace before surfacing (ms)
    uint32_t sonar_timeout_ms = 2000;      // sonar data loss before surfacing (ms)
};

class TrackFailsafe
{
public:
    explicit TrackFailsafe(const FailsafeConfig &cfg = FailsafeConfig()) : _cfg(cfg) {}

    void reset()
    {
        _state = TrackState::TRACKING;
        _target_lost = false;
        _target_lost_since_ms = 0;
    }

    // Advance the state machine. target_age_ms / sonar_age_ms are the ages of
    // the newest target fix / sonar data. now_ms is AP_HAL::millis().
    // SURFACE is latched: once entered, only reset() leaves it.
    void update(uint32_t target_age_ms, uint32_t sonar_age_ms, uint32_t now_ms)
    {
        if (_state == TrackState::SURFACE) {
            return;
        }
        // losing obstacle sensing is never safe to keep tracking through
        if (sonar_age_ms > _cfg.sonar_timeout_ms) {
            _state = TrackState::SURFACE;
            return;
        }
        if (target_age_ms <= _cfg.target_fresh_ms) {
            _state = TrackState::TRACKING;
            _target_lost = false;
            return;
        }
        // target lost
        if (!_target_lost) {
            _target_lost = true;
            _target_lost_since_ms = now_ms;
            _state = TrackState::HOLD;
            return;
        }
        if (now_ms - _target_lost_since_ms >= _cfg.target_hold_timeout_ms) {
            _state = TrackState::SURFACE;
        } else {
            _state = TrackState::HOLD;
        }
    }

    TrackState state() const { return _state; }

private:
    FailsafeConfig _cfg;
    TrackState _state = TrackState::TRACKING;
    bool _target_lost = false;
    uint32_t _target_lost_since_ms = 0;
};

// Velocity actually commanded for a state. Only TRACKING moves the vehicle;
// HOLD and SURFACE command zero horizontal velocity, so losing the target
// never drives toward the last known position.
inline Vec2 command_velocity(TrackState state, const Vec2 &track_vel_ne)
{
    if (state == TrackState::TRACKING) {
        return track_vel_ne;
    }
    return Vec2{0.0f, 0.0f};
}

}  // namespace track_logic
