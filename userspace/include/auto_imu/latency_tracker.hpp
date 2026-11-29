// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace auto_imu {

struct LatencySummary {
    uint64_t count = 0;
    uint64_t negative_clamped = 0;
    double min_us = 0.0;
    double mean_us = 0.0;
    double p50_us = 0.0;
    double p95_us = 0.0;
    double p99_us = 0.0;
    double p999_us = 0.0;
    double max_us = 0.0;
};

class LatencyTracker {
   public:
    static constexpr std::size_t kNumBuckets = 641U;

    LatencyTracker() noexcept = default;

    void reset() noexcept;
    void record_delta(uint64_t now_ns, uint64_t earlier_ns) noexcept;
    void record_ns(uint64_t delta_ns) noexcept;

    uint64_t count() const noexcept { return count_; }
    uint64_t negative_clamped() const noexcept { return negative_clamped_; }
    LatencySummary summarize() const noexcept;

   private:
    static std::size_t bucket_index(uint64_t us) noexcept;
    static double bucket_upper_us(std::size_t idx, double max_us) noexcept;
    double percentile_us(double q) const noexcept;

    std::array<uint64_t, kNumBuckets> buckets_{};
    uint64_t count_ = 0;
    uint64_t negative_clamped_ = 0;
    uint64_t min_ns_ = 0;
    uint64_t max_ns_ = 0;
    long double sum_ns_ = 0.0L;
};

}  // namespace auto_imu
