// SPDX-License-Identifier: GPL-2.0
#include <atomic>
#include <cstdlib>
#include <iostream>
#include <new>
#include <vector>

#include "auto_imu/fusion_pipeline.hpp"

namespace {

std::atomic<bool> g_track_alloc{false};
std::atomic<std::size_t> g_alloc_count{0};
std::atomic<std::size_t> g_alloc_bytes{0};

void* tracked_alloc(std::size_t size) {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1U, std::memory_order_relaxed);
        g_alloc_bytes.fetch_add(size, std::memory_order_relaxed);
    }
    if (size == 0U) {
        size = 1U;
    }
    void* p = std::malloc(size);
    if (!p) {
        throw std::bad_alloc();
    }
    return p;
}

}  // namespace

void* operator new(std::size_t size) {
    return tracked_alloc(size);
}

void* operator new[](std::size_t size) {
    return tracked_alloc(size);
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1U, std::memory_order_relaxed);
        g_alloc_bytes.fetch_add(size, std::memory_order_relaxed);
    }
    if (size == 0U) {
        size = 1U;
    }
    return std::malloc(size);
}

void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1U, std::memory_order_relaxed);
        g_alloc_bytes.fetch_add(size, std::memory_order_relaxed);
    }
    if (size == 0U) {
        size = 1U;
    }
    return std::malloc(size);
}

void operator delete(void* ptr) noexcept {
    std::free(ptr);
}

void operator delete[](void* ptr) noexcept {
    std::free(ptr);
}

void operator delete(void* ptr, std::size_t) noexcept {
    std::free(ptr);
}

void operator delete[](void* ptr, std::size_t) noexcept {
    std::free(ptr);
}

void operator delete(void* ptr, const std::nothrow_t&) noexcept {
    std::free(ptr);
}

void operator delete[](void* ptr, const std::nothrow_t&) noexcept {
    std::free(ptr);
}

static bool verify_filter_zero_alloc(auto_imu::FilterType filter) {
    constexpr std::size_t kBatchSize = 64U;
    constexpr std::size_t kBatches = 50U;

    std::vector<struct auto_imu_sample> batch(kBatchSize);
    auto_imu::PipelineConfig cfg;
    cfg.filter = filter;
    cfg.nominal_rate_hz = 200.0;
    auto_imu::FusionPipeline pipeline(cfg);

    uint64_t ts = 1000000000ULL;
    uint64_t seq = 1ULL;

    g_alloc_count.store(0U, std::memory_order_relaxed);
    g_alloc_bytes.store(0U, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_seq_cst);

    for (std::size_t b = 0; b < kBatches; ++b) {
        for (std::size_t i = 0; i < kBatchSize; ++i) {
            // Exercise a 5-second jump + seq gap mid-stream
            if (b == 10U && i == 0U) {
                ts += 5000000000ULL;
                seq += 5ULL;
            } else {
                ts += 5000000ULL;
                seq += 1ULL;
            }
            batch[i].timestamp_ns = ts;
            batch[i].seq = seq;
            batch[i].accel[0] = static_cast<int16_t>((i % 32U) * 10U);
            batch[i].accel[1] = 0;
            batch[i].accel[2] = 4096;
            batch[i].gyro[0] = 100;
            batch[i].gyro[1] = -50;
            batch[i].gyro[2] = 0;
            batch[i].flags = AUTO_IMU_PACK_FLAGS(AUTO_IMU_ACCEL_RANGE_4G,
                                                 AUTO_IMU_GYRO_RANGE_500DPS,
                                                 AUTO_IMU_PROFILE_CORNERING, 0U);
        }
        pipeline.process_batch(batch.data(), batch.size(), ts + 80000ULL);
    }

    const auto snap = pipeline.snapshot();
    g_track_alloc.store(false, std::memory_order_seq_cst);

    const std::size_t allocs = g_alloc_count.load(std::memory_order_relaxed);
    const std::size_t bytes = g_alloc_bytes.load(std::memory_order_relaxed);
    if (allocs != 0U || bytes != 0U) {
        std::cerr << "FAIL: Hot loop allocated " << allocs << " time(s), "
                  << bytes << " bytes\n";
        return false;
    }
    if (snap.samples_processed != kBatchSize * kBatches) {
        std::cerr << "FAIL: Unexpected sample count " << snap.samples_processed << "\n";
        return false;
    }
    if (!snap.kalman_positive_definite) {
        std::cerr << "FAIL: Kalman covariance lost positive definiteness\n";
        return false;
    }
    return true;
}

int main() {
    if (!verify_filter_zero_alloc(auto_imu::FilterType::kKalman)) {
        return 1;
    }
    if (!verify_filter_zero_alloc(auto_imu::FilterType::kComplementary)) {
        return 1;
    }
    std::cout << "[PASS] test_zero_alloc (Kalman + Complementary: 0 allocations)\n";
    return 0;
}
