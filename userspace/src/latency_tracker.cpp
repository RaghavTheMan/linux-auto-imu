// SPDX-License-Identifier: GPL-2.0
#include "auto_imu/latency_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace auto_imu {

void LatencyTracker::reset() noexcept {
    buckets_.fill(0U);
    count_ = 0;
    negative_clamped_ = 0;
    min_ns_ = 0;
    max_ns_ = 0;
    sum_ns_ = 0.0L;
}

std::size_t LatencyTracker::bucket_index(uint64_t us) noexcept {
    if (us < 1000ULL) {
        return static_cast<std::size_t>(us / 10ULL);
    }
    if (us < 10000ULL) {
        return 100U + static_cast<std::size_t>((us - 1000ULL) / 50ULL);
    }
    if (us < 100000ULL) {
        return 280U + static_cast<std::size_t>((us - 10000ULL) / 500ULL);
    }
    if (us < 1000000ULL) {
        return 460U + static_cast<std::size_t>((us - 100000ULL) / 5000ULL);
    }
    return 640U;
}

double LatencyTracker::bucket_upper_us(std::size_t idx, double max_us) noexcept {
    if (idx < 100U) {
        return static_cast<double>((idx + 1U) * 10U);
    }
    if (idx < 280U) {
        return 1000.0 + static_cast<double>((idx - 100U + 1U) * 50U);
    }
    if (idx < 460U) {
        return 10000.0 + static_cast<double>((idx - 280U + 1U) * 500U);
    }
    if (idx < 640U) {
        return 100000.0 + static_cast<double>((idx - 460U + 1U) * 5000U);
    }
    return max_us;
}

void LatencyTracker::record_delta(uint64_t now_ns, uint64_t earlier_ns) noexcept {
    if (now_ns < earlier_ns) {
        ++negative_clamped_;
        record_ns(0ULL);
        return;
    }
    record_ns(now_ns - earlier_ns);
}

void LatencyTracker::record_ns(uint64_t delta_ns) noexcept {
    if (count_ == 0U) {
        min_ns_ = delta_ns;
        max_ns_ = delta_ns;
    } else {
        if (delta_ns < min_ns_) {
            min_ns_ = delta_ns;
        }
        if (delta_ns > max_ns_) {
            max_ns_ = delta_ns;
        }
    }
    ++count_;
    sum_ns_ += static_cast<long double>(delta_ns);

    const uint64_t us = delta_ns / 1000ULL;
    ++buckets_[bucket_index(us)];
}

double LatencyTracker::percentile_us(double q) const noexcept {
    if (count_ == 0U) {
        return 0.0;
    }
    const double min_us = static_cast<double>(min_ns_) / 1000.0;
    const double max_us = static_cast<double>(max_ns_) / 1000.0;

    uint64_t target = static_cast<uint64_t>(
        std::ceil(q * static_cast<double>(count_)));
    if (target < 1U) {
        target = 1U;
    }
    if (target > count_) {
        target = count_;
    }

    uint64_t cumulative = 0;
    for (std::size_t i = 0; i < kNumBuckets; ++i) {
        cumulative += buckets_[i];
        if (cumulative >= target) {
            const double upper = bucket_upper_us(i, max_us);
            return std::max(min_us, std::min(upper, max_us));
        }
    }
    return max_us;
}

LatencySummary LatencyTracker::summarize() const noexcept {
    LatencySummary s{};
    s.count = count_;
    s.negative_clamped = negative_clamped_;
    if (count_ == 0U) {
        return s;
    }

    s.min_us = static_cast<double>(min_ns_) / 1000.0;
    s.max_us = static_cast<double>(max_ns_) / 1000.0;
    s.mean_us = static_cast<double>(sum_ns_ / static_cast<long double>(count_)) /
                1000.0;
    s.p50_us = percentile_us(0.50);
    s.p95_us = std::max(s.p50_us, percentile_us(0.95));
    s.p99_us = std::max(s.p95_us, percentile_us(0.99));
    s.p999_us = std::max(s.p99_us, percentile_us(0.999));
    return s;
}

}  // namespace auto_imu
