#pragma once

#include <stdint.h>
#include "config.h"
#include "ld2451_protocol.h"

enum class RiskLevel : uint8_t {
    SAFE = 0,
    LOW = 1,
    MEDIUM = 2,
    HIGH = 3,
    CRITICAL = 4,
    UNCERTAIN = 5
};

enum class WarningType : uint8_t {
    NONE = 0,
    LOW_ADVISORY = 1,
    MEDIUM_CAUTION = 2,
    HIGH_WARNING = 3,
    EMERGENCY = 4,
    STALE_DATA = 5,
    SENSOR_FAULT = 6
};

enum class TrackStatus : uint8_t {
    INACTIVE = 0,
    TENTATIVE = 1,
    CONFIRMED = 2,
    COASTING = 3
};

struct TrackedTargetState {
    bool active;
    uint16_t track_id; // SOFTWARE_ASSIGNED_TRACK_ID
    TrackStatus status;
    float distance_m;
    float range_rate_mps;    // dR/dt
    float closing_speed_mps; // -dR/dt (+ approaching)
    float angle_deg;
    bool has_angle;
    float vehicle_x_m;
    float vehicle_y_m;
    bool has_vehicle_xy;
    bool in_zone;
    bool ttc_valid;
    float ttc_s;
    uint8_t snr;
    uint16_t hits;
    uint16_t missed_frames;
    uint32_t last_update_ms;
    uint32_t last_seen_ms;
};

struct BlindSpotDecision {
    uint32_t frame_id;
    uint32_t timestamp_ms;
    bool frame_valid;
    bool is_stale;
    bool any_zone_occupied;
    RiskLevel risk_level;
    WarningType warning_type;
    bool warning_active;
    bool emergency_active;
    bool stale_data_warning;
    bool sensor_fault_warning;
    bool min_ttc_valid;
    float min_ttc_s;
    float nearest_distance_m;
    uint8_t active_track_count;
    TrackedTargetState tracks[MAX_TRACKS];
    char status_reason[96];
};

class BlindSpotProcessor {
public:
    BlindSpotProcessor();

    void reset();
    BlindSpotDecision processFrame(const LD2451Frame& frame, uint32_t now_ms);
    BlindSpotDecision evaluateStaleTimeout(uint32_t now_ms);

    uint32_t lastValidFrameMs() const { return last_valid_frame_ms_; }
    bool hasReceivedValidFrame() const { return has_valid_frame_; }

private:
    TrackedTargetState tracks_[MAX_TRACKS];
    uint16_t next_track_id_;
    bool has_valid_frame_;
    uint32_t last_valid_frame_ms_;

    WarningType active_warning_;
    uint32_t pending_hazard_start_ms_;
    bool has_pending_hazard_;
    uint32_t clear_start_ms_;
    bool has_clear_start_;

    void coastAllTracks(uint32_t now_ms);
    void updateDerivedGeometryAndZone(TrackedTargetState& trk);
    RiskLevel evaluateTargetRisk(const TrackedTargetState& trk, bool& out_ttc_valid, float& out_ttc_s) const;
    WarningType mapRiskToWarning(RiskLevel risk, bool is_stale, bool frame_valid) const;
    void updateWarningStateMachine(
        WarningType desired,
        uint32_t now_ms,
        BlindSpotDecision& decision
    );
};

const char* riskLevelName(RiskLevel lvl);
const char* warningTypeName(WarningType wtype);
const char* trackStatusName(TrackStatus st);
