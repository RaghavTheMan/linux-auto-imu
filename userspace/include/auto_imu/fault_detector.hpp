// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstdint>

#include "auto_imu/uapi_contract.hpp"

namespace auto_imu {

struct FaultBits {
    static constexpr uint32_t kNone = 0U;
    static constexpr uint32_t kSaturation = 1U << 0;
    static constexpr uint32_t kStuckSensor = 1U << 1;
    static constexpr uint32_t kHighGImpact = 1U << 2;
    static constexpr uint32_t kSeqGap = 1U << 3;
};

struct FaultDetectorConfig {
    uint32_t stuck_threshold_samples = 16U;
    double impact_threshold_g = 6.0;
    int16_t saturation_rail = AUTO_IMU_ADC_MAX;
};

struct FaultSummary {
    uint64_t saturation_samples = 0;
    uint64_t stuck_samples = 0;
    uint64_t impact_samples = 0;
    uint64_t seq_gap_events = 0;
    uint64_t non_monotonic_seq_events = 0;
    uint64_t total_dropped_seq = 0;
    uint64_t kernel_flag_sat_samples = 0;
    uint64_t kernel_flag_stuck_samples = 0;
    uint64_t kernel_flag_impact_samples = 0;
    uint64_t kernel_flag_clipped_samples = 0;
};

class FaultDetector {
   public:
    explicit FaultDetector(
        const FaultDetectorConfig& cfg = FaultDetectorConfig{}) noexcept;

    void reset() noexcept;
    uint32_t process(const struct auto_imu_sample& raw,
                     const DecodedSample& decoded) noexcept;

    const FaultSummary& summary() const noexcept { return summary_; }
    const FaultDetectorConfig& config() const noexcept { return config_; }

   private:
    FaultDetectorConfig config_;
    FaultSummary summary_{};
    bool has_last_sample_ = false;
    int16_t last_accel_[3] = {0, 0, 0};
    int16_t last_gyro_[3] = {0, 0, 0};
    uint32_t consecutive_identical_ = 0;
    bool has_last_seq_ = false;
    uint64_t last_seq_ = 0;
};

}  // namespace auto_imu
