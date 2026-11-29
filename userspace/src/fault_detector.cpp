// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/fault_detector.hpp"

#include <cmath>

namespace auto_imu {

FaultDetector::FaultDetector(const FaultDetectorConfig& cfg) noexcept
    : config_(cfg) {
    if (config_.stuck_threshold_samples == 0U) {
        config_.stuck_threshold_samples = 1U;
    }
    if (config_.saturation_rail < 1) {
        config_.saturation_rail = AUTO_IMU_ADC_MAX;
    }
}

void FaultDetector::reset() noexcept {
    summary_ = FaultSummary{};
    has_last_sample_ = false;
    for (int i = 0; i < 3; ++i) {
        last_accel_[i] = 0;
        last_gyro_[i] = 0;
    }
    consecutive_identical_ = 0;
    has_last_seq_ = false;
    last_seq_ = 0;
}

uint32_t FaultDetector::process(const struct auto_imu_sample& raw,
                                const DecodedSample& decoded) noexcept {
    uint32_t faults = FaultBits::kNone;

    if (decoded.clipped) {
        ++summary_.kernel_flag_clipped_samples;
    }
    if (decoded.fault_sat) {
        ++summary_.kernel_flag_sat_samples;
    }
    if (decoded.fault_stuck) {
        ++summary_.kernel_flag_stuck_samples;
    }
    if (decoded.fault_impact) {
        ++summary_.kernel_flag_impact_samples;
    }

    // 1. Saturation detection (either ADC rail or kernel clipped flag)
    bool saturated = decoded.clipped;
    const int32_t rail = static_cast<int32_t>(config_.saturation_rail);
    for (int i = 0; i < 3 && !saturated; ++i) {
        const int32_t a = static_cast<int32_t>(raw.accel[i]);
        const int32_t g = static_cast<int32_t>(raw.gyro[i]);
        if (a >= rail || a <= -rail || g >= rail || g <= -rail) {
            saturated = true;
        }
    }
    if (saturated) {
        faults |= FaultBits::kSaturation;
        ++summary_.saturation_samples;
    }

    // 2. Stuck-sensor detection (all 6 raw ADC channels frozen across N samples)
    if (!has_last_sample_) {
        has_last_sample_ = true;
        consecutive_identical_ = 1U;
    } else {
        bool same = true;
        for (int i = 0; i < 3; ++i) {
            if (raw.accel[i] != last_accel_[i] || raw.gyro[i] != last_gyro_[i]) {
                same = false;
                break;
            }
        }
        if (same) {
            ++consecutive_identical_;
        } else {
            consecutive_identical_ = 1U;
        }
    }
    for (int i = 0; i < 3; ++i) {
        last_accel_[i] = raw.accel[i];
        last_gyro_[i] = raw.gyro[i];
    }
    if (consecutive_identical_ >= config_.stuck_threshold_samples) {
        faults |= FaultBits::kStuckSensor;
        ++summary_.stuck_samples;
    }

    // 3. High-G impact detection
    const double ax = decoded.accel_g[0];
    const double ay = decoded.accel_g[1];
    const double az = decoded.accel_g[2];
    const double g_mag = std::sqrt(ax * ax + ay * ay + az * az);
    if (std::isfinite(g_mag) && g_mag >= config_.impact_threshold_g) {
        faults |= FaultBits::kHighGImpact;
        ++summary_.impact_samples;
    }

    // 4. Sequence continuity check
    if (has_last_seq_) {
        if (raw.seq > last_seq_ + 1ULL) {
            faults |= FaultBits::kSeqGap;
            ++summary_.seq_gap_events;
            summary_.total_dropped_seq += (raw.seq - last_seq_ - 1ULL);
        } else if (raw.seq <= last_seq_) {
            faults |= FaultBits::kSeqGap;
            ++summary_.seq_gap_events;
            ++summary_.non_monotonic_seq_events;
        }
    } else {
        has_last_seq_ = true;
    }
    last_seq_ = raw.seq;

    return faults;
}

}  // namespace auto_imu
