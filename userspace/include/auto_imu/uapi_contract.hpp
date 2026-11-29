// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "auto_imu.h"

namespace auto_imu {

static_assert(sizeof(struct auto_imu_sample) == 32,
              "auto_imu_sample must remain 32 bytes");
static_assert(offsetof(struct auto_imu_sample, timestamp_ns) == 0,
              "timestamp_ns offset mismatch");
static_assert(offsetof(struct auto_imu_sample, seq) == 8,
              "seq offset mismatch");
static_assert(offsetof(struct auto_imu_sample, accel) == 16,
              "accel offset mismatch");
static_assert(offsetof(struct auto_imu_sample, gyro) == 22,
              "gyro offset mismatch");
static_assert(offsetof(struct auto_imu_sample, flags) == 28,
              "flags offset mismatch");

static_assert(sizeof(struct auto_imu_config) == 32,
              "auto_imu_config must remain 32 bytes");
static_assert(offsetof(struct auto_imu_config, rate_hz) == 0,
              "rate_hz offset mismatch");
static_assert(offsetof(struct auto_imu_config, accel_range_idx) == 4,
              "accel_range_idx offset mismatch");
static_assert(offsetof(struct auto_imu_config, gyro_range_idx) == 8,
              "gyro_range_idx offset mismatch");
static_assert(offsetof(struct auto_imu_config, profile) == 12,
              "profile offset mismatch");
static_assert(offsetof(struct auto_imu_config, fault_mask) == 16,
              "fault_mask offset mismatch");
static_assert(offsetof(struct auto_imu_config, noise_level) == 20,
              "noise_level offset mismatch");
static_assert(offsetof(struct auto_imu_config, reserved) == 24,
              "reserved offset mismatch");

static_assert(sizeof(struct auto_imu_client_stats) == 32,
              "auto_imu_client_stats must remain 32 bytes");
static_assert(offsetof(struct auto_imu_client_stats, enqueued) == 0,
              "enqueued offset mismatch");
static_assert(offsetof(struct auto_imu_client_stats, read_samples) == 8,
              "read_samples offset mismatch");
static_assert(offsetof(struct auto_imu_client_stats, overruns) == 16,
              "overruns offset mismatch");
static_assert(offsetof(struct auto_imu_client_stats, fifo_used) == 24,
              "fifo_used offset mismatch");
static_assert(offsetof(struct auto_imu_client_stats, fifo_cap) == 28,
              "fifo_cap offset mismatch");

struct DecodedSample {
    uint64_t timestamp_ns = 0;
    uint64_t seq = 0;
    double accel_g[3] = {0.0, 0.0, 0.0};
    double gyro_dps[3] = {0.0, 0.0, 0.0};
    uint32_t accel_range_idx = 0;
    uint32_t gyro_range_idx = 0;
    uint32_t profile = 0;
    uint32_t flags = 0;
    bool clipped = false;
    bool fault_sat = false;
    bool fault_stuck = false;
    bool fault_impact = false;
};

constexpr double accel_lsb_per_g(uint32_t accel_range_idx) noexcept {
    return static_cast<double>(16384U >> (accel_range_idx & 0x3U));
}

constexpr double gyro_fs_dps(uint32_t gyro_range_idx) noexcept {
    return static_cast<double>(250U << (gyro_range_idx & 0x3U));
}

DecodedSample decode_sample(const struct auto_imu_sample& raw) noexcept;

const char* profile_to_string(uint32_t profile) noexcept;
bool parse_profile(const std::string& text, uint32_t& out_profile) noexcept;

uint32_t accel_range_g(uint32_t accel_range_idx) noexcept;
bool parse_accel_range_g(const std::string& text, uint32_t& out_idx) noexcept;

uint32_t gyro_range_dps(uint32_t gyro_range_idx) noexcept;
bool parse_gyro_range_dps(const std::string& text, uint32_t& out_idx) noexcept;

bool parse_fault_mask(const std::string& text, uint32_t& out_mask) noexcept;

}  // namespace auto_imu
