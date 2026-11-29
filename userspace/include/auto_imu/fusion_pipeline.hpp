// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "auto_imu/attitude_filter.hpp"
#include "auto_imu/fault_detector.hpp"
#include "auto_imu/latency_tracker.hpp"
#include "auto_imu/uapi_contract.hpp"

namespace auto_imu {

enum class FilterType {
    kKalman = 0,
    kComplementary = 1
};

const char* filter_type_to_string(FilterType t) noexcept;

struct PipelineConfig {
    FilterType filter = FilterType::kKalman;
    double complementary_alpha = 0.98;
    double nominal_rate_hz = static_cast<double>(AUTO_IMU_DEFAULT_RATE_HZ);
    FaultDetectorConfig fault_cfg{};
};

struct PipelineStats {
    FilterType filter = FilterType::kKalman;
    uint64_t samples_processed = 0;
    uint64_t batches_read = 0;
    uint64_t first_seq = 0;
    uint64_t last_seq = 0;
    uint64_t first_timestamp_ns = 0;
    uint64_t last_timestamp_ns = 0;
    uint64_t dt_clamped_count = 0;

    AttitudeEstimate last_attitude{};
    double min_roll_deg = 0.0;
    double max_roll_deg = 0.0;
    double min_pitch_deg = 0.0;
    double max_pitch_deg = 0.0;
    bool kalman_positive_definite = true;
    double kalman_cov_trace = 0.0;

    FaultSummary faults{};
    LatencySummary latency{};
    LatencySummary period{};
};

class FusionPipeline {
   public:
    explicit FusionPipeline(const PipelineConfig& cfg = PipelineConfig{}) noexcept;

    void reset(const PipelineConfig& cfg) noexcept;
    void process_batch(const struct auto_imu_sample* samples,
                       std::size_t count,
                       uint64_t read_ts_ns) noexcept;

    PipelineStats snapshot() const noexcept;

   private:
    PipelineConfig cfg_{};
    double nominal_dt_sec_ = 1.0 / static_cast<double>(AUTO_IMU_DEFAULT_RATE_HZ);
    ComplementaryFilter comp_filter_;
    KalmanAttitudeFilter kalman_filter_;
    FaultDetector fault_detector_;
    LatencyTracker latency_tracker_;
    LatencyTracker period_tracker_;

    uint64_t samples_processed_ = 0;
    uint64_t batches_read_ = 0;
    uint64_t first_seq_ = 0;
    uint64_t last_seq_ = 0;
    uint64_t first_ts_ns_ = 0;
    uint64_t prev_ts_ns_ = 0;
    uint64_t dt_clamped_count_ = 0;

    AttitudeEstimate last_attitude_{};
    double min_roll_deg_ = 0.0;
    double max_roll_deg_ = 0.0;
    double min_pitch_deg_ = 0.0;
    double max_pitch_deg_ = 0.0;
};

}  // namespace auto_imu
