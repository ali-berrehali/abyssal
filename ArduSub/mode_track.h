// Track mode for ArduSub: follow an underwater target while avoiding
// obstacles with a forward sonar.
//
// The target is fed as a range/bearing fix (see set_target_fix) and the
// forward sonar as sector distances (see set_forward_sonar, or automatically
// from AP_Proximity). The mode holds a standoff distance from the target and
// stops or steers away when an obstacle gets too close. Losing the target
// holds position for a short grace period and then surfaces; losing sonar
// data surfaces directly. See ArduSub/track/README.md and track_logic.h.

#pragma once

#include "mode.h"
#include "track_logic.h"

class ModeTrack : public ModeAlthold
{

public:
    // constructor
    ModeTrack();

    void run() override;

    bool init(bool ignore_checks) override;

    bool requires_GPS() const override { return true; }
    bool requires_altitude() const override { return true; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return true; }

    // Set the latest target fix. Range is in meters, bearing in degrees
    // relative to the vehicle heading, timestamp is AP_HAL::millis().
    // Returns false if the fix is rejected (bad range or too old). To be fed
    // by a MAVLink/GCS target feed; no MAVLink message exists for this yet.
    bool set_target_fix(float range_m, float bearing_deg, uint32_t timestamp_ms);

    // Set forward sonar sector distances (bearings relative to vehicle
    // heading). Timestamp is AP_HAL::millis(). Returns false if rejected.
    // AP_Proximity data, when available, takes precedence over this feed.
    bool set_forward_sonar(const track_logic::SonarSector *sectors, uint8_t count, uint32_t timestamp_ms);

    track_logic::TrackState track_state() const { return failsafe.state(); }

protected:

    const char *name() const override { return "Track"; }
    const char *name4() const override { return "TRCK"; }
    Mode::Number number() const override { return Mode::Number::TRACK; }

private:

    // default tuning; the standoff distance comes from TRACK_DIST_M
    static constexpr float TRACK_DEADBAND_M = 0.5f;
    static constexpr float TRACK_MAX_SPEED_MS = 1.0f;
    static constexpr float TRACK_GAIN = 0.5f;            // 1/s
    static constexpr float TRACK_CAUTION_M = 2.0f;       // slow down inside this
    static constexpr float TRACK_CRITICAL_M = 0.75f;     // stop inside this
    static constexpr float TRACK_MIN_RANGE_M = 0.1f;
    static constexpr float TRACK_MAX_RANGE_M = 200.0f;
    static constexpr uint32_t TRACK_FIX_MAX_AGE_MS = 1000;
    static constexpr uint8_t TRACK_MAX_SONAR_SECTORS = 8;

    void update_sonar_from_proximity();
    void drive_horizontal(const track_logic::Vec2 &vel_ne_ms);
    void ascend_to_surface();
    void report_state_change();

    track_logic::TrackFailsafe failsafe;
    track_logic::TrackState last_reported_state;
    bool last_blocked;

    bool target_fix_valid;
    float target_range_m;
    float target_bearing_deg;
    uint32_t target_fix_timestamp_ms;

    track_logic::SonarSector sonar_sectors[TRACK_MAX_SONAR_SECTORS];
    uint8_t sonar_sector_count;
    uint32_t sonar_last_update_ms;
};
