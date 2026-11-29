#include "blindspot_logic.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static constexpr float DEG_TO_RAD_F = 0.017453292519943295f;

const char* riskLevelName(RiskLevel lvl) {
    switch (lvl) {
        case RiskLevel::SAFE:      return "SAFE";
        case RiskLevel::LOW:       return "LOW";
        case RiskLevel::MEDIUM:    return "MEDIUM";
        case RiskLevel::HIGH:      return "HIGH";
        case RiskLevel::CRITICAL:  return "CRITICAL";
        case RiskLevel::UNCERTAIN: return "UNCERTAIN";
        default:                   return "UNCERTAIN";
    }
}

const char* warningTypeName(WarningType wtype) {
    switch (wtype) {
        case WarningType::NONE:           return "NONE";
        case WarningType::LOW_ADVISORY:   return "LOW_ADVISORY";
        case WarningType::MEDIUM_CAUTION: return "MEDIUM_CAUTION";
        case WarningType::HIGH_WARNING:   return "HIGH_WARNING";
        case WarningType::EMERGENCY:      return "EMERGENCY";
        case WarningType::STALE_DATA:     return "STALE_DATA";
        case WarningType::SENSOR_FAULT:   return "SENSOR_FAULT";
        default:                          return "SENSOR_FAULT";
    }
}

const char* trackStatusName(TrackStatus st) {
    switch (st) {
        case TrackStatus::TENTATIVE: return "TENTATIVE";
        case TrackStatus::CONFIRMED: return "CONFIRMED";
        case TrackStatus::COASTING:  return "COASTING";
        default:                     return "INACTIVE";
    }
}

BlindSpotProcessor::BlindSpotProcessor()
    : next_track_id_(1),
      has_valid_frame_(false),
      last_valid_frame_ms_(0),
      active_warning_(WarningType::NONE),
      pending_hazard_start_ms_(0),
      has_pending_hazard_(false),
      clear_start_ms_(0),
      has_clear_start_(false) {
    memset(tracks_, 0, sizeof(tracks_));
}

void BlindSpotProcessor::reset() {
    memset(tracks_, 0, sizeof(tracks_));
    next_track_id_ = 1;
    has_valid_frame_ = false;
    last_valid_frame_ms_ = 0;
    active_warning_ = WarningType::NONE;
    has_pending_hazard_ = false;
    has_clear_start_ = false;
}

void BlindSpotProcessor::updateDerivedGeometryAndZone(TrackedTargetState& trk) {
    trk.in_zone = false;
    trk.has_vehicle_xy = false;

    if (trk.distance_m < ZONE_MIN_RANGE_M || trk.distance_m > ZONE_MAX_RANGE_M) {
        return;
    }

    if (!SENSOR_ANGLE_SUPPORTED || !trk.has_angle) {
        // Range-only fallback: cannot laterally localize, evaluate along mounted side range
        trk.in_zone = true;
        return;
    }

    if (fabsf(trk.angle_deg) > SENSOR_FOV_HALF_DEG) {
        return;
    }

    float phi_rad = (SENSOR_MOUNT_YAW_DEG + static_cast<float>(SENSOR_ANGLE_SIGN) * trk.angle_deg) * DEG_TO_RAD_F;
    trk.vehicle_x_m = SENSOR_MOUNT_X_M + trk.distance_m * cosf(phi_rad);
    trk.vehicle_y_m = SENSOR_MOUNT_Y_M + trk.distance_m * sinf(phi_rad);
    trk.has_vehicle_xy = true;

    if (trk.vehicle_x_m >= ZONE_X_MIN_M && trk.vehicle_x_m <= ZONE_X_MAX_M &&
        trk.vehicle_y_m >= ZONE_Y_MIN_M && trk.vehicle_y_m <= ZONE_Y_MAX_M) {
        trk.in_zone = true;
    }
}

void BlindSpotProcessor::coastAllTracks(uint32_t now_ms) {
    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        if (!tracks_[i].active) {
            continue;
        }
        float dt = static_cast<float>(now_ms - tracks_[i].last_update_ms) / 1000.0f;
        if (dt > 0.0f && dt <= 2.0f) {
            float pred_d = tracks_[i].distance_m + dt * tracks_[i].range_rate_mps;
            tracks_[i].distance_m = pred_d > 0.0f ? pred_d : 0.0f;
        }
        tracks_[i].last_update_ms = now_ms;
        tracks_[i].missed_frames++;
        if (tracks_[i].status == TrackStatus::CONFIRMED) {
            tracks_[i].status = TrackStatus::COASTING;
        }
        if (tracks_[i].missed_frames > MAX_MISSED_FRAMES ||
            (now_ms - tracks_[i].last_seen_ms) > TRACK_TIMEOUT_MS) {
            tracks_[i].active = false;
            tracks_[i].status = TrackStatus::INACTIVE;
        } else {
            updateDerivedGeometryAndZone(tracks_[i]);
        }
    }
}

RiskLevel BlindSpotProcessor::evaluateTargetRisk(
    const TrackedTargetState& trk,
    bool& out_ttc_valid,
    float& out_ttc_s
) const {
    out_ttc_valid = false;
    out_ttc_s = 0.0f;

    if (!trk.in_zone) {
        return RiskLevel::SAFE;
    }

    bool is_approaching = trk.closing_speed_mps > MIN_CLOSING_SPEED_MPS;
    if (is_approaching && trk.distance_m >= 0.0f) {
        out_ttc_valid = true;
        out_ttc_s = trk.distance_m / trk.closing_speed_mps;
    }

    if (trk.distance_m <= CRITICAL_DISTANCE_M ||
        (out_ttc_valid && out_ttc_s <= CRITICAL_TTC_S)) {
        return RiskLevel::CRITICAL;
    }
    if (trk.distance_m <= HIGH_DISTANCE_M ||
        (out_ttc_valid && out_ttc_s <= HIGH_TTC_S)) {
        return RiskLevel::HIGH;
    }
    if (trk.distance_m <= MEDIUM_DISTANCE_M ||
        (out_ttc_valid && out_ttc_s <= MEDIUM_TTC_S)) {
        return RiskLevel::MEDIUM;
    }
    return RiskLevel::LOW;
}

WarningType BlindSpotProcessor::mapRiskToWarning(
    RiskLevel risk,
    bool is_stale,
    bool frame_valid
) const {
    if (is_stale) {
        return WarningType::STALE_DATA;
    }
    if (!frame_valid || risk == RiskLevel::UNCERTAIN) {
        return WarningType::SENSOR_FAULT;
    }
    switch (risk) {
        case RiskLevel::CRITICAL: return WarningType::EMERGENCY;
        case RiskLevel::HIGH:     return WarningType::HIGH_WARNING;
        case RiskLevel::MEDIUM:   return WarningType::MEDIUM_CAUTION;
        case RiskLevel::LOW:      return WarningType::LOW_ADVISORY;
        default:                  return WarningType::NONE;
    }
}

void BlindSpotProcessor::updateWarningStateMachine(
    WarningType desired,
    uint32_t now_ms,
    BlindSpotDecision& decision
) {
    static constexpr uint8_t PRIORITY[7] = {0, 1, 2, 3, 6, 4, 5};
    bool is_fault_or_stale = (desired == WarningType::SENSOR_FAULT || desired == WarningType::STALE_DATA);
    bool immediate = is_fault_or_stale || (desired == WarningType::EMERGENCY && EMERGENCY_IMMEDIATE);

    if (desired != WarningType::NONE) {
        has_clear_start_ = false;
        if (active_warning_ == WarningType::NONE) {
            if (!has_pending_hazard_) {
                pending_hazard_start_ms_ = now_ms;
                has_pending_hazard_ = true;
            }
            if (immediate || (now_ms - pending_hazard_start_ms_) >= WARNING_PERSISTENCE_MS) {
                active_warning_ = desired;
                has_pending_hazard_ = false;
            }
        } else if (desired != active_warning_) {
            if (PRIORITY[static_cast<uint8_t>(desired)] > PRIORITY[static_cast<uint8_t>(active_warning_)]) {
                active_warning_ = desired;
            } else {
                active_warning_ = desired;
            }
        }
    } else {
        has_pending_hazard_ = false;
        if (active_warning_ != WarningType::NONE) {
            if (!has_clear_start_) {
                clear_start_ms_ = now_ms;
                has_clear_start_ = true;
            }
            if ((now_ms - clear_start_ms_) >= WARNING_RELEASE_MS) {
                active_warning_ = WarningType::NONE;
                has_clear_start_ = false;
            }
        }
    }

    decision.warning_type = active_warning_;
    decision.warning_active = (active_warning_ != WarningType::NONE);
    decision.emergency_active = (active_warning_ == WarningType::EMERGENCY);
    decision.stale_data_warning = (active_warning_ == WarningType::STALE_DATA);
    decision.sensor_fault_warning = (active_warning_ == WarningType::SENSOR_FAULT);
}

BlindSpotDecision BlindSpotProcessor::processFrame(const LD2451Frame& frame, uint32_t now_ms) {
    BlindSpotDecision decision;
    memset(&decision, 0, sizeof(decision));
    decision.frame_id = frame.frame_id;
    decision.timestamp_ms = now_ms;
    decision.frame_valid = frame.is_valid;
    decision.nearest_distance_m = -1.0f;

    if (!frame.is_valid) {
        coastAllTracks(now_ms);
        decision.risk_level = RiskLevel::UNCERTAIN;
        snprintf(decision.status_reason, sizeof(decision.status_reason), "%s", frame.fault_reason);
        WarningType desired = mapRiskToWarning(decision.risk_level, false, false);
        updateWarningStateMachine(desired, now_ms, decision);
        for (size_t i = 0; i < MAX_TRACKS; ++i) {
            if (tracks_[i].active) {
                decision.tracks[decision.active_track_count++] = tracks_[i];
            }
        }
        return decision;
    }

    has_valid_frame_ = true;
    last_valid_frame_ms_ = now_ms;

    // 1. Validate detections
    bool det_valid[LD2451_MAX_TARGETS] = {false};
    for (uint8_t d = 0; d < frame.target_count; ++d) {
        const LD2451Target& t = frame.targets[d];
        if (t.distance_m >= MIN_VALID_RANGE_M &&
            t.distance_m <= MAX_VALID_RANGE_M &&
            fabsf(t.radial_velocity_mps) <= MAX_ABS_RADIAL_VEL_MPS &&
            fabsf(static_cast<float>(t.angle_deg)) <= MAX_ABS_ANGLE_DEG &&
            static_cast<float>(t.snr) >= MIN_SNR_THRESHOLD) {
            det_valid[d] = true;
        }
    }

    // 2. Nearest-neighbor gated 1-to-1 association
    bool track_matched[MAX_TRACKS] = {false};
    bool det_matched[LD2451_MAX_TARGETS] = {false};

    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        if (!tracks_[i].active) {
            continue;
        }
        float dt = static_cast<float>(now_ms - tracks_[i].last_update_ms) / 1000.0f;
        if (dt < 0.0f) dt = 0.0f;
        if (dt > 2.0f) dt = 2.0f;
        float pred_dist = tracks_[i].distance_m + dt * tracks_[i].range_rate_mps;

        int best_det = -1;
        float best_err = MAX_ASSOC_DIST_M + 1.0f;
        for (uint8_t d = 0; d < frame.target_count; ++d) {
            if (!det_valid[d] || det_matched[d]) {
                continue;
            }
            float err = fabsf(frame.targets[d].distance_m - pred_dist);
            if (err <= MAX_ASSOC_DIST_M && err < best_err) {
                best_err = err;
                best_det = static_cast<int>(d);
            }
        }

        if (best_det >= 0) {
            det_matched[best_det] = true;
            track_matched[i] = true;
            const LD2451Target& det = frame.targets[best_det];

            if (dt >= 0.001f) {
                float residual = det.distance_m - pred_dist;
                float est_dist = pred_dist + FILTER_ALPHA * residual;
                tracks_[i].distance_m = est_dist > 0.0f ? est_dist : 0.0f;
                tracks_[i].range_rate_mps += (FILTER_BETA / dt) * residual;
            } else {
                tracks_[i].distance_m = det.distance_m;
            }
            tracks_[i].closing_speed_mps = -tracks_[i].range_rate_mps;
            if (tracks_[i].has_angle) {
                tracks_[i].angle_deg = (1.0f - FILTER_ANGLE_ALPHA) * tracks_[i].angle_deg +
                                       FILTER_ANGLE_ALPHA * static_cast<float>(det.angle_deg);
            } else {
                tracks_[i].angle_deg = static_cast<float>(det.angle_deg);
                tracks_[i].has_angle = true;
            }
            tracks_[i].snr = det.snr;
            tracks_[i].hits++;
            tracks_[i].missed_frames = 0;
            tracks_[i].last_update_ms = now_ms;
            tracks_[i].last_seen_ms = now_ms;
            if (tracks_[i].hits >= MIN_HITS_TO_CONFIRM) {
                tracks_[i].status = TrackStatus::CONFIRMED;
            }
            updateDerivedGeometryAndZone(tracks_[i]);
        }
    }

    // 3. Coast or delete unmatched tracks
    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        if (!tracks_[i].active || track_matched[i]) {
            continue;
        }
        float dt = static_cast<float>(now_ms - tracks_[i].last_update_ms) / 1000.0f;
        if (dt > 0.0f && dt <= 2.0f) {
            float pred_d = tracks_[i].distance_m + dt * tracks_[i].range_rate_mps;
            tracks_[i].distance_m = pred_d > 0.0f ? pred_d : 0.0f;
        }
        tracks_[i].last_update_ms = now_ms;
        tracks_[i].missed_frames++;
        if (tracks_[i].status == TrackStatus::CONFIRMED) {
            tracks_[i].status = TrackStatus::COASTING;
        }
        if (tracks_[i].missed_frames > MAX_MISSED_FRAMES ||
            (now_ms - tracks_[i].last_seen_ms) > TRACK_TIMEOUT_MS) {
            tracks_[i].active = false;
            tracks_[i].status = TrackStatus::INACTIVE;
        } else {
            updateDerivedGeometryAndZone(tracks_[i]);
        }
    }

    // 4. Create new tracks for unmatched valid detections
    for (uint8_t d = 0; d < frame.target_count; ++d) {
        if (!det_valid[d] || det_matched[d]) {
            continue;
        }
        for (size_t i = 0; i < MAX_TRACKS; ++i) {
            if (!tracks_[i].active) {
                const LD2451Target& det = frame.targets[d];
                memset(&tracks_[i], 0, sizeof(TrackedTargetState));
                tracks_[i].active = true;
                tracks_[i].track_id = next_track_id_++;
                tracks_[i].status = (MIN_HITS_TO_CONFIRM <= 1) ? TrackStatus::CONFIRMED : TrackStatus::TENTATIVE;
                tracks_[i].distance_m = det.distance_m;
                tracks_[i].closing_speed_mps = det.radial_velocity_mps;
                tracks_[i].range_rate_mps = -det.radial_velocity_mps;
                tracks_[i].angle_deg = static_cast<float>(det.angle_deg);
                tracks_[i].has_angle = true;
                tracks_[i].snr = det.snr;
                tracks_[i].hits = 1;
                tracks_[i].missed_frames = 0;
                tracks_[i].last_update_ms = now_ms;
                tracks_[i].last_seen_ms = now_ms;
                updateDerivedGeometryAndZone(tracks_[i]);
                break;
            }
        }
    }

    // 5. Evaluate risk across active tracks
    RiskLevel overall = RiskLevel::SAFE;
    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        if (!tracks_[i].active) {
            continue;
        }
        bool ttc_valid = false;
        float ttc_s = 0.0f;
        RiskLevel tr = evaluateTargetRisk(tracks_[i], ttc_valid, ttc_s);
        tracks_[i].ttc_valid = ttc_valid;
        tracks_[i].ttc_s = ttc_s;

        if (tracks_[i].in_zone) {
            decision.any_zone_occupied = true;
            if (decision.nearest_distance_m < 0.0f || tracks_[i].distance_m < decision.nearest_distance_m) {
                decision.nearest_distance_m = tracks_[i].distance_m;
            }
            if (ttc_valid && (!decision.min_ttc_valid || ttc_s < decision.min_ttc_s)) {
                decision.min_ttc_valid = true;
                decision.min_ttc_s = ttc_s;
            }
            if (static_cast<uint8_t>(tr) > static_cast<uint8_t>(overall)) {
                overall = tr;
            }
        }
        decision.tracks[decision.active_track_count++] = tracks_[i];
    }

    decision.risk_level = overall;
    snprintf(
        decision.status_reason,
        sizeof(decision.status_reason),
        decision.any_zone_occupied ? "Zone occupied" : "Clear"
    );
    WarningType desired = mapRiskToWarning(overall, false, true);
    updateWarningStateMachine(desired, now_ms, decision);
    return decision;
}

BlindSpotDecision BlindSpotProcessor::evaluateStaleTimeout(uint32_t now_ms) {
    coastAllTracks(now_ms);
    BlindSpotDecision decision;
    memset(&decision, 0, sizeof(decision));
    decision.timestamp_ms = now_ms;
    decision.frame_valid = false;
    decision.is_stale = true;
    decision.risk_level = RiskLevel::UNCERTAIN;
    decision.nearest_distance_m = -1.0f;
    snprintf(decision.status_reason, sizeof(decision.status_reason), "Stale/silent HLK-LD2451 UART stream");

    WarningType desired = mapRiskToWarning(RiskLevel::UNCERTAIN, true, false);
    updateWarningStateMachine(desired, now_ms, decision);
    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        if (tracks_[i].active) {
            decision.tracks[decision.active_track_count++] = tracks_[i];
        }
    }
    return decision;
}
