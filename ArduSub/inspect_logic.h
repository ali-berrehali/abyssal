#pragma once

// inspect_logic.h
//
// Pure, hardware-free logic for the ArduSub INSPECT mode (seabed / pipeline
// inspection mission). This header has no vehicle-framework dependencies and compiles
// standalone with g++ so the mission logic can be unit tested on a host.
//
// Components:
//   - CorridorGrid: lawnmower (boustrophedon) waypoint grid over a pipeline
//     corridor.
//   - MissionStateMachine: IDLE -> TRANSIT -> SURVEY -> RETURN -> DONE, with
//     HOLD on sensor loss and RETURN on abort or survey completion.
//   - AltitudeController: proportional vertical velocity command holding a
//     desired altitude above the seabed.
//   - PhotoTrigger: distance-based photo/video capture points along a
//     survey line.
//
// All distances are in metres, all positions in a local North-East (NE)
// frame, all velocities in metres per second (positive = ascending).

#include <cmath>
#include <cstdint>

namespace inspect {

// 2D point in a local North-East frame, metres from an arbitrary origin.
struct PointNE {
    PointNE() = default;
    PointNE(float north_m_, float east_m_) : north_m(north_m_), east_m(east_m_) {}
    float north_m = 0.0f;
    float east_m = 0.0f;
};

// Geometry of the pipeline corridor to survey.
struct CorridorConfig {
    PointNE start;              // pipeline start point, NE metres
    PointNE end;                // pipeline end point, NE metres
    float width_m = 10.0f;      // corridor width across the pipeline, metres
    float lane_spacing_m = 2.0f;// spacing between adjacent survey lanes, metres
};

// Lawnmower (boustrophedon) waypoint grid covering a pipeline corridor.
//
// Lanes run parallel to the pipeline, spaced lane_spacing_m apart across the
// corridor width. Adjacent lanes are traversed in opposite directions, so the
// vehicle never has to backtrack. Each lane contributes two waypoints (its
// two ends), so waypoint_count() == 2 * lane_count().
class CorridorGrid
{
public:
    CorridorGrid() = default;

    explicit CorridorGrid(const CorridorConfig &config) :
        config_(config)
    {
        build();
    }

    // Number of survey lanes across the corridor (at least 1).
    uint16_t lane_count() const { return lane_count_; }

    // Total number of waypoints in the grid (2 per lane).
    uint16_t waypoint_count() const { return static_cast<uint16_t>(2 * lane_count_); }

    // Waypoint by index, 0 <= index < waypoint_count(). Out of range indices
    // return the last waypoint.
    PointNE waypoint(uint16_t index) const
    {
        if (lane_count_ == 0) {
            return PointNE{};
        }
        if (index >= waypoint_count()) {
            index = static_cast<uint16_t>(waypoint_count() - 1);
        }
        const uint16_t lane = static_cast<uint16_t>(index / 2);
        const bool first_end = (index % 2) == 0;
        PointNE a;
        PointNE b;
        lane_ends(lane, a, b);
        // Even lanes run start -> end, odd lanes run end -> start.
        if ((lane % 2) == 0) {
            return first_end ? a : b;
        }
        return first_end ? b : a;
    }

private:
    void build()
    {
        // Degenerate geometry still yields a single lane along the pipeline.
        if (!(config_.lane_spacing_m > 0.0f) || !(config_.width_m > 0.0f)) {
            lane_count_ = 1;
            return;
        }
        const uint16_t lanes = static_cast<uint16_t>(std::floor(config_.width_m / config_.lane_spacing_m)) + 1;
        lane_count_ = lanes > 0 ? lanes : 1;
    }

    // Endpoints of one lane, before the boustrophedon direction flip.
    // a is on the pipeline-start side, b on the pipeline-end side.
    void lane_ends(uint16_t lane, PointNE &a, PointNE &b) const
    {
        // Unit vector along the pipeline.
        float dn = config_.end.north_m - config_.start.north_m;
        float de = config_.end.east_m - config_.start.east_m;
        const float len = std::sqrt(dn * dn + de * de);
        if (len > 0.0f) {
            dn /= len;
            de /= len;
        } else {
            dn = 1.0f;
            de = 0.0f;
        }
        // Unit vector across the corridor (90 degrees clockwise from along).
        const float pn = -de;
        const float pe = dn;

        // Lane offset measured from the corridor centreline. Lanes start at
        // -width/2 so the outermost lanes sit on the corridor edges.
        const float offset_m = -0.5f * config_.width_m + static_cast<float>(lane) * config_.lane_spacing_m;

        a.north_m = config_.start.north_m + pn * offset_m;
        a.east_m = config_.start.east_m + pe * offset_m;
        b.north_m = config_.end.north_m + pn * offset_m;
        b.east_m = config_.end.east_m + pe * offset_m;
    }

    CorridorConfig config_;
    uint16_t lane_count_ = 0;
};

// Mission states for a pipeline inspection run.
enum class State : uint8_t {
    IDLE,       // mission loaded, not started
    TRANSIT,    // travelling to the first survey waypoint
    SURVEY,     // running the survey grid
    HOLD,       // holding position while the rangefinder/DVL input is lost
    RETURN,     // returning to the mission start point
    DONE        // mission finished at the start point
};

// Inputs sampled once per update tick by the flight mode.
struct StateInputs {
    bool waypoint_reached = false;  // current target waypoint reached
    bool sensor_healthy = true;     // rangefinder/DVL input healthy
    bool abort = false;             // operator abort requested
    bool survey_complete = false;   // all grid waypoints visited
};

// Deterministic state machine for the inspection mission.
//
//   IDLE --start()--> TRANSIT --waypoint reached--> SURVEY
//   SURVEY --sensor lost--> HOLD --sensor recovered--> SURVEY
//   SURVEY --complete / abort--> RETURN --waypoint reached--> DONE
//
// Sensor loss in TRANSIT also enters HOLD and resumes TRANSIT on recovery.
// RETURN does not need the rangefinder, so sensor loss there is ignored.
class MissionStateMachine
{
public:
    MissionStateMachine() = default;

    State state() const { return state_; }

    // Start the mission. Only valid from IDLE. Returns true on success.
    bool start()
    {
        if (state_ != State::IDLE) {
            return false;
        }
        state_ = State::TRANSIT;
        return true;
    }

    // Request an abort. From TRANSIT, SURVEY or HOLD this moves the mission
    // to RETURN. No effect from IDLE or DONE.
    void abort()
    {
        if (state_ == State::TRANSIT || state_ == State::SURVEY || state_ == State::HOLD) {
            state_ = State::RETURN;
        }
    }

    void update(const StateInputs &inputs)
    {
        if (inputs.abort) {
            abort();
            return;
        }

        switch (state_) {
        case State::IDLE:
        case State::DONE:
            break;

        case State::TRANSIT:
            if (!inputs.sensor_healthy) {
                enter_hold();
            } else if (inputs.waypoint_reached) {
                state_ = State::SURVEY;
            }
            break;

        case State::SURVEY:
            if (!inputs.sensor_healthy) {
                enter_hold();
            } else if (inputs.survey_complete) {
                state_ = State::RETURN;
            }
            break;

        case State::HOLD:
            if (inputs.sensor_healthy) {
                state_ = hold_resume_state_;
            }
            break;

        case State::RETURN:
            if (inputs.waypoint_reached) {
                state_ = State::DONE;
            }
            break;
        }
    }

private:
    void enter_hold()
    {
        hold_resume_state_ = state_;
        state_ = State::HOLD;
    }

    State state_ = State::IDLE;
    State hold_resume_state_ = State::TRANSIT;
};

// Proportional controller holding a desired altitude above the seabed.
//
// The output is a vertical velocity command in metres per second, positive
// when the vehicle must ascend (current altitude below target) and negative
// when it must descend. The output is clamped to sane limits so a bad
// rangefinder reading can never command an extreme climb or dive.
struct AltitudeController {
    float kp = 0.5f;            // (m/s) of vertical velocity per metre of error
    float max_climb_ms = 0.5f;  // fastest allowed ascent, m/s
    float max_sink_ms = 0.5f;   // fastest allowed descent, m/s (magnitude)

    // current_alt_m and desired_alt_m are altitudes above the seabed.
    float compute(float current_alt_m, float desired_alt_m) const
    {
        const float error_m = desired_alt_m - current_alt_m;
        float velocity_ms = kp * error_m;
        if (velocity_ms > max_climb_ms) {
            velocity_ms = max_climb_ms;
        } else if (velocity_ms < -max_sink_ms) {
            velocity_ms = -max_sink_ms;
        }
        return velocity_ms;
    }
};

// Distance-based photo/video capture trigger.
//
// The flight mode feeds in the cumulative distance travelled along the
// current survey line; update() returns true when the vehicle has travelled
// at least spacing_m since the last capture.
class PhotoTrigger
{
public:
    PhotoTrigger() = default;

    explicit PhotoTrigger(float spacing_m) :
        spacing_m_(spacing_m)
    {
        reset();
    }

    void set_spacing_m(float spacing_m)
    {
        spacing_m_ = spacing_m;
        reset();
    }

    void reset()
    {
        next_trigger_m_ = spacing_m_;
        last_distance_m_ = 0.0f;
        trigger_count_ = 0;
    }

    // distance_along_line_m is the cumulative distance travelled along the
    // survey line, in metres. Returns true when a capture is due now.
    // A non-positive spacing never triggers.
    bool update(float distance_along_line_m)
    {
        last_distance_m_ = distance_along_line_m;
        if (!(spacing_m_ > 0.0f)) {
            return false;
        }
        if (distance_along_line_m >= next_trigger_m_) {
            next_trigger_m_ += spacing_m_;
            trigger_count_++;
            return true;
        }
        return false;
    }

    // Distance remaining until the next capture, in metres.
    float distance_to_next_m() const
    {
        const float remaining_m = next_trigger_m_ - last_distance_m_;
        return remaining_m > 0.0f ? remaining_m : 0.0f;
    }

    uint32_t trigger_count() const { return trigger_count_; }

private:
    float spacing_m_ = 0.0f;
    float next_trigger_m_ = 0.0f;
    float last_distance_m_ = 0.0f;
    uint32_t trigger_count_ = 0;
};

} // namespace inspect
