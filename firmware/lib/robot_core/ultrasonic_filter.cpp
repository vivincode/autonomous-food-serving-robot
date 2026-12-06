#include "ultrasonic_filter.h"

#include <algorithm>
#include <cmath>

namespace robot_core {

UltrasonicBank::UltrasonicBank(const UltrasonicBankConfig& cfg) : cfg_(cfg) {
    reset_all();
}

void UltrasonicBank::reset_all() {
    for (int i = 0; i < 3; ++i) {
        const auto id = static_cast<UltrasonicId>(i);
        latest_[i] = UltrasonicReading{id, 0.0f, UltrasonicStatus::TIMEOUT, 0, 0.0f, generation_[i]};
        filtered_[i] = UltrasonicReading{id, 0.0f, UltrasonicStatus::TIMEOUT, 0, 0.0f, generation_[i]};
        hist_pos_[i] = 0;
        hist_count_[i] = 0;
        last_valid_ms_[i] = 0;
        consecutive_failures_[i] = 0;
        timeout_count_[i] = 0;
        obstacle_latched_[i] = false;
    }
}

void UltrasonicBank::reset_channel(UltrasonicId id) {
    const uint8_t idx = static_cast<uint8_t>(id);
    if (idx >= 3) return;
    ++generation_[idx];
    if (generation_[idx] == 0) generation_[idx] = 1;
    hist_pos_[idx] = 0;
    hist_count_[idx] = 0;
    obstacle_latched_[idx] = false;
    latest_[idx] = UltrasonicReading{id, 0.0f, UltrasonicStatus::STALE, 0, 0.0f, generation_[idx]};
    filtered_[idx] = UltrasonicReading{id, 0.0f, UltrasonicStatus::STALE, 0, 0.0f, generation_[idx]};
}

uint32_t UltrasonicBank::channel_generation(UltrasonicId id) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    return (idx < 3) ? generation_[idx] : 0;
}

bool UltrasonicBank::ingest(const UltrasonicReading& raw) {
    const uint8_t idx = static_cast<uint8_t>(raw.id);
    if (idx >= 3) return false;
    if (raw.generation != 0 && raw.generation != generation_[idx]) {
        return false; // Discard echo from before servo moved
    }

    UltrasonicReading clean = raw;
    if (clean.status == UltrasonicStatus::OK) {
        if (!std::isfinite(clean.distance_m) || clean.distance_m < cfg_.min_valid_m) {
            clean.status = UltrasonicStatus::INVALID;
            clean.distance_m = 0.0f;
        } else if (clean.distance_m > cfg_.max_range_m) {
            clean.status = UltrasonicStatus::OUT_OF_RANGE;
            clean.distance_m = 0.0f;
        }
    } else if (clean.status != UltrasonicStatus::OUT_OF_RANGE) {
        clean.distance_m = 0.0f;
    }

    latest_[idx] = clean;

    if (clean.status == UltrasonicStatus::OK || clean.status == UltrasonicStatus::OUT_OF_RANGE) {
        last_valid_ms_[idx] = (clean.timestamp_ms > 0) ? clean.timestamp_ms : 1;
        consecutive_failures_[idx] = 0;
    } else {
        ++consecutive_failures_[idx];
        ++timeout_count_[idx];
    }

    update_filtered(idx);
    return true;
}

void UltrasonicBank::update_filtered(uint8_t idx) {
    hist_[idx][hist_pos_[idx]] = latest_[idx];
    hist_pos_[idx] = (hist_pos_[idx] + 1) % 3;
    if (hist_count_[idx] < 3) ++hist_count_[idx];

    float ok_vals[3] = {0.0f, 0.0f, 0.0f};
    int ok_n = 0;
    int oor_n = 0;
    int fail_n = 0;

    for (uint8_t i = 0; i < hist_count_[idx]; ++i) {
        const auto& h = hist_[idx][i];
        if (h.status == UltrasonicStatus::OK && h.distance_m >= cfg_.min_valid_m && h.distance_m <= cfg_.max_range_m) {
            ok_vals[ok_n++] = h.distance_m;
        } else if (h.status == UltrasonicStatus::OUT_OF_RANGE) {
            ++oor_n;
        } else {
            ++fail_n;
        }
    }

    UltrasonicReading out = latest_[idx];
    if (ok_n >= 2) {
        std::sort(ok_vals, ok_vals + ok_n);
        out.status = UltrasonicStatus::OK;
        if (ok_n == 3) {
            out.distance_m = ok_vals[1]; // Exact 3-sample median
        } else if ((ok_vals[1] - ok_vals[0]) <= cfg_.spike_reject_diff_m) {
            out.distance_m = 0.5f * (ok_vals[0] + ok_vals[1]);
        } else {
            // Two OK readings disagree strongly; trust the latest OK if present, else closer reading.
            out.distance_m = (latest_[idx].status == UltrasonicStatus::OK) ? latest_[idx].distance_m : ok_vals[0];
        }
    } else if (oor_n >= 2) {
        out.status = UltrasonicStatus::OUT_OF_RANGE;
        out.distance_m = 0.0f;
    } else if (fail_n >= 2) {
        out.status = (latest_[idx].status == UltrasonicStatus::TIMEOUT ||
                      latest_[idx].status == UltrasonicStatus::INVALID)
                         ? latest_[idx].status
                         : UltrasonicStatus::TIMEOUT;
        out.distance_m = 0.0f;
    } else {
        // Only 1 sample or mixed unconfirmed readings so far after reset: do not emit unconfirmed OK/OOR.
        out.status = (latest_[idx].status == UltrasonicStatus::TIMEOUT ||
                      latest_[idx].status == UltrasonicStatus::INVALID)
                         ? latest_[idx].status
                         : UltrasonicStatus::INVALID;
        out.distance_m = 0.0f;
    }
    filtered_[idx] = out;
}

UltrasonicReading UltrasonicBank::latest(UltrasonicId id) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    return (idx < 3) ? latest_[idx] : UltrasonicReading{};
}

UltrasonicReading UltrasonicBank::filtered(UltrasonicId id, uint32_t now_ms, uint32_t max_age_ms) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    if (idx >= 3) return UltrasonicReading{};
    UltrasonicReading r = filtered_[idx];
    if (max_age_ms > 0) {
        if (r.timestamp_ms == 0 || now_ms < r.timestamp_ms || (now_ms - r.timestamp_ms) > max_age_ms) {
            r.status = UltrasonicStatus::STALE;
            r.distance_m = 0.0f;
        }
    }
    return r;
}

bool UltrasonicBank::is_sensor_healthy(UltrasonicId id, uint32_t now_ms, uint32_t fault_timeout_ms) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    if (idx >= 3) return false;
    if (consecutive_failures_[idx] >= cfg_.consecutive_fail_fault) return false;
    if (last_valid_ms_[idx] == 0) return false;
    if (now_ms >= last_valid_ms_[idx] && (now_ms - last_valid_ms_[idx]) > fault_timeout_ms) return false;
    return true;
}

bool UltrasonicBank::first_faulted_sensor(uint32_t now_ms, uint32_t fault_timeout_ms, UltrasonicId& out_id) const {
    for (int i = 0; i < 3; ++i) {
        if (consecutive_failures_[i] >= cfg_.consecutive_fail_fault) {
            out_id = static_cast<UltrasonicId>(i);
            return true;
        }
        if (now_ms > fault_timeout_ms) {
            if (last_valid_ms_[i] == 0 || (now_ms - last_valid_ms_[i]) > fault_timeout_ms) {
                out_id = static_cast<UltrasonicId>(i);
                return true;
            }
        }
    }
    return false;
}

bool UltrasonicBank::any_sensor_faulted(uint32_t now_ms, uint32_t fault_timeout_ms) const {
    UltrasonicId dummy = UltrasonicId::CENTER;
    return first_faulted_sensor(now_ms, fault_timeout_ms, dummy);
}

uint32_t UltrasonicBank::last_valid_ms(UltrasonicId id) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    return (idx < 3) ? last_valid_ms_[idx] : 0;
}

uint32_t UltrasonicBank::last_any_valid_ms() const {
    return std::max(last_valid_ms_[0], std::max(last_valid_ms_[1], last_valid_ms_[2]));
}

uint32_t UltrasonicBank::total_timeout_count() const {
    return timeout_count_[0] + timeout_count_[1] + timeout_count_[2];
}

uint32_t UltrasonicBank::consecutive_failures(UltrasonicId id) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    return (idx < 3) ? consecutive_failures_[idx] : 0;
}

uint8_t UltrasonicBank::confirmed_sample_count(UltrasonicId id) const {
    const uint8_t idx = static_cast<uint8_t>(id);
    return (idx < 3) ? hist_count_[idx] : 0;
}

ForwardThreatResult UltrasonicBank::evaluate_forward_threat(uint32_t now_ms,
                                                            uint32_t max_age_ms,
                                                            float stop_dist_m,
                                                            float hysteresis_m,
                                                            float half_width_m,
                                                            float center_angle_rad,
                                                            bool center_settling,
                                                            float center_offset_x_m,
                                                            float side_offset_x_m,
                                                            float left_angle_rad,
                                                            float right_angle_rad) {
    ForwardThreatResult res;
    const float angles[3] = {center_angle_rad, left_angle_rad, right_angle_rad};
    const float offsets_x[3] = {center_offset_x_m, side_offset_x_m, side_offset_x_m};

    for (int i = 0; i < 3; ++i) {
        if (i == 0 && (center_settling || std::fabs(center_angle_rad) > 0.28f)) {
            continue;
        }
        const auto id = static_cast<UltrasonicId>(i);
        const auto f = filtered(id, now_ms, max_age_ms);
        if (f.status == UltrasonicStatus::OUT_OF_RANGE) {
            res.any_healthy_forward_sensor = true;
            obstacle_latched_[i] = false;
            continue;
        }
        if (f.status != UltrasonicStatus::OK) {
            // Do NOT clear latch on TIMEOUT/INVALID/STALE, and do NOT count as healthy.
            if (obstacle_latched_[i]) {
                res.threat = true;
                res.source = id;
            }
            continue;
        }
        res.any_healthy_forward_sensor = true;
        // Distance measured directly in front of the mounted sensor face (conservative: never add extra standoff slack).
        const float effective_fwd = f.distance_m * std::cos(angles[i]);
        const float lat = std::fabs(f.distance_m * std::sin(angles[i]));
        (void)offsets_x;

        if (res.min_forward_dist_m < 0.0f || effective_fwd < res.min_forward_dist_m) {
            res.min_forward_dist_m = effective_fwd;
        }

        const float thresh = obstacle_latched_[i] ? (stop_dist_m + hysteresis_m) : stop_dist_m;
        if (effective_fwd >= 0.0f && effective_fwd <= thresh && lat <= half_width_m) {
            obstacle_latched_[i] = true;
            res.threat = true;
            res.source = id;
        } else {
            obstacle_latched_[i] = false;
        }
    }
    return res;
}

const char* UltrasonicBank::status_str(UltrasonicStatus s) {
    switch (s) {
        case UltrasonicStatus::OK:           return "ok";
        case UltrasonicStatus::OUT_OF_RANGE: return "out_of_range";
        case UltrasonicStatus::TIMEOUT:      return "timeout";
        case UltrasonicStatus::INVALID:      return "invalid";
        case UltrasonicStatus::STALE:        return "stale";
    }
    return "invalid";
}

} // namespace robot_core
