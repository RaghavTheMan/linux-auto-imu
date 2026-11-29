// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/fusion_pipeline.hpp"

#include <cmath>

namespace auto_imu {

const char* filter_type_to_string(FilterType t) noexcept {
    switch (t) {
        case FilterType::kKalman:
            return "kalman";
        case FilterType::kComplementary:
            return "complementary";
        default:
            return "unknown";
    }
}

FusionPipeline::FusionPipeline(const PipelineConfig& cfg) noexcept {
    reset(cfg);
}

void FusionPipeline::reset(const PipelineConfig& cfg) noexcept {
    cfg_ = cfg;
    const double rate =
        (std::isfinite(cfg.nominal_rate_hz) && cfg.nominal_rate_hz >= 1.0)
            ? cfg.nominal_rate_hz
            : static_cast<double>(AUTO_IMU_DEFAULT_RATE_HZ);
    nominal_dt_sec_ = clamp_dt(1.0 / rate);

    comp_filter_.set_alpha(cfg.complementary_alpha);
    comp_filter_.reset();
    kalman_filter_.reset();
    fault_detector_ = FaultDetector(cfg.fault_cfg);
    latency_tracker_.reset();
    period_tracker_.reset();

    samples_processed_ = 0;
    batches_read_ = 0;
    first_seq_ = 0;
    last_seq_ = 0;
    first_ts_ns_ = 0;
    prev_ts_ns_ = 0;
    dt_clamped_count_ = 0;
    last_attitude_ = AttitudeEstimate{};
    min_roll_deg_ = 0.0;
    max_roll_deg_ = 0.0;
    min_pitch_deg_ = 0.0;
    max_pitch_deg_ = 0.0;
}

void FusionPipeline::process_batch(const struct auto_imu_sample* samples,
                                   std::size_t count,
                                   uint64_t read_ts_ns) noexcept {
    if (samples == nullptr || count == 0U) {
        return;
    }

    ++batches_read_;

    for (std::size_t i = 0; i < count; ++i) {
        const struct auto_imu_sample& raw = samples[i];
        const DecodedSample decoded = decode_sample(raw);

        bool clamped = false;
        const double dt = compute_clamped_dt(prev_ts_ns_, raw.timestamp_ns,
                                             nominal_dt_sec_, &clamped);
        if (clamped) {
            ++dt_clamped_count_;
        }

        if (prev_ts_ns_ != 0U) {
            period_tracker_.record_delta(raw.timestamp_ns, prev_ts_ns_);
        } else {
            first_ts_ns_ = raw.timestamp_ns;
            first_seq_ = raw.seq;
        }
        prev_ts_ns_ = raw.timestamp_ns;
        last_seq_ = raw.seq;

        latency_tracker_.record_delta(read_ts_ns, raw.timestamp_ns);
        (void)fault_detector_.process(raw, decoded);

        if (cfg_.filter == FilterType::kKalman) {
            last_attitude_ =
                kalman_filter_.update(decoded.accel_g, decoded.gyro_dps, dt);
        } else {
            last_attitude_ =
                comp_filter_.update(decoded.accel_g, decoded.gyro_dps, dt);
        }

        if (samples_processed_ == 0U) {
            min_roll_deg_ = last_attitude_.roll_deg;
            max_roll_deg_ = last_attitude_.roll_deg;
            min_pitch_deg_ = last_attitude_.pitch_deg;
            max_pitch_deg_ = last_attitude_.pitch_deg;
        } else {
            if (last_attitude_.roll_deg < min_roll_deg_) {
                min_roll_deg_ = last_attitude_.roll_deg;
            }
            if (last_attitude_.roll_deg > max_roll_deg_) {
                max_roll_deg_ = last_attitude_.roll_deg;
            }
            if (last_attitude_.pitch_deg < min_pitch_deg_) {
                min_pitch_deg_ = last_attitude_.pitch_deg;
            }
            if (last_attitude_.pitch_deg > max_pitch_deg_) {
                max_pitch_deg_ = last_attitude_.pitch_deg;
            }
        }

        ++samples_processed_;
    }
}

PipelineStats FusionPipeline::snapshot() const noexcept {
    PipelineStats s{};
    s.filter = cfg_.filter;
    s.samples_processed = samples_processed_;
    s.batches_read = batches_read_;
    s.first_seq = first_seq_;
    s.last_seq = last_seq_;
    s.first_timestamp_ns = first_ts_ns_;
    s.last_timestamp_ns = prev_ts_ns_;
    s.dt_clamped_count = dt_clamped_count_;
    s.last_attitude = last_attitude_;
    s.min_roll_deg = min_roll_deg_;
    s.max_roll_deg = max_roll_deg_;
    s.min_pitch_deg = min_pitch_deg_;
    s.max_pitch_deg = max_pitch_deg_;
    s.kalman_positive_definite = kalman_filter_.roll_axis().is_positive_definite() &&
                                 kalman_filter_.pitch_axis().is_positive_definite();
    s.kalman_cov_trace = kalman_filter_.roll_axis().covariance_trace() +
                         kalman_filter_.pitch_axis().covariance_trace();
    s.faults = fault_detector_.summary();
    s.latency = latency_tracker_.summarize();
    s.period = period_tracker_.summarize();
    return s;
}

}  // namespace auto_imu
