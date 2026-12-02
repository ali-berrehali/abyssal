#pragma once

#include "mode.h"
#include "inspect_logic.h"

// ModeInspect: seabed / pipeline inspection mission.
//
// The vehicle flies a lawnmower (boustrophedon) grid over a pipeline
// corridor, holding a fixed altitude above the seabed with the rangefinder
// and taking a photo at regular intervals along each survey lane.
//
// Mission flow (see inspect_logic.h for the state machine):
//   TRANSIT to the first grid waypoint, SURVEY the grid, RETURN to the
//   mission start point, DONE. Sensor loss holds position (HOLD) until the
//   rangefinder recovers; an abort returns to the start point.
//
// Mission settings come from the INSPECT_ALT_M, INSPECT_SPEED_M and
// INSPECT_PHOTO_M parameters; corridor geometry is fixed defaults in
// mode_inspect.cpp. See inspect/README.md.
class ModeInspect : public ModeAlthold
{

public:
    // inherit constructor
    using ModeAlthold::ModeAlthold;

    void run() override;

    bool init(bool ignore_checks) override;

    bool requires_GPS() const override { return true; }
    bool requires_altitude() const override { return true; }
    bool allows_arming(bool from_gcs) const override { return true; }
    bool is_autopilot() const override { return true; }

    // Request an abort of the running mission. The vehicle returns to the
    // mission start point. Callable from GCS or scripting.
    void abort_mission();

protected:

    const char *name() const override { return "Inspect"; }
    const char *name4() const override { return "INSP"; }
    Mode::Number number() const override { return Mode::Number::INSPECT; }

private:

    // (Re)build the survey grid from the current position and heading.
    void build_grid();

    // Drive the vehicle towards a waypoint (NEU, cm) using the waypoint
    // controller, holding altitude above the seabed with the rangefinder.
    // Returns true when the waypoint controller reports arrival.
    bool drive_to_waypoint(const Vector3f &destination_neu_cm);

    // Hold the current horizontal position and depth.
    void hold_position();

    // Trigger the camera once. Returns true when a picture was taken.
    bool trigger_camera();

    // Current horizontal position in NE metres, from the position controller.
    Vector2f get_position_ne_m() const;

    inspect::CorridorGrid grid;
    inspect::MissionStateMachine state_machine;
    inspect::AltitudeController altitude_controller;
    inspect::PhotoTrigger photo_trigger;

    Vector3f mission_start_neu_cm;  // position where the mode was entered
    Vector3f active_destination_neu_cm;  // last destination sent to wp_nav
    bool has_active_destination = false;
    uint16_t current_waypoint = 0;  // index into the survey grid
    bool grid_ready = false;

    // Distance travelled along the survey line, for the photo trigger.
    float survey_distance_m = 0.0f;
    Vector2f last_position_ne_m;
    bool abort_requested = false;
};
