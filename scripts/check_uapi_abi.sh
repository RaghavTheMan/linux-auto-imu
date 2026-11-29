#!/usr/bin/env bash
# Verifies include/uapi/auto_imu.h ABI layout under both C11 (gcc) and C++17 (g++).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "${TMP_DIR}"' EXIT

cat > "${TMP_DIR}/abi_check.c" <<'EOF'
#include <stddef.h>
#include <stdio.h>
#include "auto_imu.h"

_Static_assert(sizeof(struct auto_imu_sample) == 32, "auto_imu_sample must be 32 bytes");
_Static_assert(offsetof(struct auto_imu_sample, timestamp_ns) == 0, "timestamp_ns offset != 0");
_Static_assert(offsetof(struct auto_imu_sample, seq) == 8, "seq offset != 8");
_Static_assert(offsetof(struct auto_imu_sample, accel) == 16, "accel offset != 16");
_Static_assert(offsetof(struct auto_imu_sample, gyro) == 22, "gyro offset != 22");
_Static_assert(offsetof(struct auto_imu_sample, flags) == 28, "flags offset != 28");

_Static_assert(sizeof(struct auto_imu_config) == 32, "auto_imu_config must be 32 bytes");
_Static_assert(offsetof(struct auto_imu_config, rate_hz) == 0, "rate_hz offset != 0");
_Static_assert(offsetof(struct auto_imu_config, accel_range_idx) == 4, "accel_range_idx offset != 4");
_Static_assert(offsetof(struct auto_imu_config, gyro_range_idx) == 8, "gyro_range_idx offset != 8");
_Static_assert(offsetof(struct auto_imu_config, profile) == 12, "profile offset != 12");
_Static_assert(offsetof(struct auto_imu_config, fault_mask) == 16, "fault_mask offset != 16");
_Static_assert(offsetof(struct auto_imu_config, noise_level) == 20, "noise_level offset != 20");
_Static_assert(offsetof(struct auto_imu_config, reserved) == 24, "reserved offset != 24");

_Static_assert(sizeof(struct auto_imu_client_stats) == 32, "auto_imu_client_stats must be 32 bytes");
_Static_assert(offsetof(struct auto_imu_client_stats, enqueued) == 0, "enqueued offset != 0");
_Static_assert(offsetof(struct auto_imu_client_stats, read_samples) == 8, "read_samples offset != 8");
_Static_assert(offsetof(struct auto_imu_client_stats, overruns) == 16, "overruns offset != 16");
_Static_assert(offsetof(struct auto_imu_client_stats, fifo_used) == 24, "fifo_used offset != 24");
_Static_assert(offsetof(struct auto_imu_client_stats, fifo_cap) == 28, "fifo_cap offset != 28");

int main(void)
{
	unsigned long ioctls[6] = {
		AUTO_IMU_IOC_GET_CONFIG,
		AUTO_IMU_IOC_SET_CONFIG,
		AUTO_IMU_IOC_GET_CLIENT_STATS,
		AUTO_IMU_IOC_FLUSH,
		AUTO_IMU_IOC_INJECT_FAULT,
		AUTO_IMU_IOC_RESET_STATS
	};
	for (size_t i = 0; i < 6; ++i) {
		for (size_t j = i + 1; j < 6; ++j) {
			if (ioctls[i] == ioctls[j])
				return 10;
		}
	}

	__u32 f = AUTO_IMU_PACK_FLAGS(AUTO_IMU_ACCEL_RANGE_8G,
				      AUTO_IMU_GYRO_RANGE_1000DPS,
				      AUTO_IMU_PROFILE_CORNERING,
				      AUTO_IMU_SFLAG_CLIPPED | AUTO_IMU_SFLAG_FAULT_IMPACT);
	if (AUTO_IMU_GET_ACCEL_RANGE(f) != AUTO_IMU_ACCEL_RANGE_8G)
		return 1;
	if (AUTO_IMU_GET_GYRO_RANGE(f) != AUTO_IMU_GYRO_RANGE_1000DPS)
		return 2;
	if (AUTO_IMU_GET_PROFILE(f) != AUTO_IMU_PROFILE_CORNERING)
		return 3;
	if ((f & AUTO_IMU_SFLAG_CLIPPED) == 0 || (f & AUTO_IMU_SFLAG_FAULT_IMPACT) == 0)
		return 4;
	printf("C11_UAPI_ABI_OK sample=%zu config=%zu stats=%zu\n",
	       sizeof(struct auto_imu_sample),
	       sizeof(struct auto_imu_config),
	       sizeof(struct auto_imu_client_stats));
	return 0;
}
EOF

cat > "${TMP_DIR}/abi_check.cpp" <<'EOF'
#include <array>
#include <cstddef>
#include <iostream>
#include "auto_imu.h"

static_assert(sizeof(struct auto_imu_sample) == 32, "auto_imu_sample must be 32 bytes");
static_assert(offsetof(struct auto_imu_sample, timestamp_ns) == 0, "timestamp_ns offset != 0");
static_assert(offsetof(struct auto_imu_sample, seq) == 8, "seq offset != 8");
static_assert(offsetof(struct auto_imu_sample, accel) == 16, "accel offset != 16");
static_assert(offsetof(struct auto_imu_sample, gyro) == 22, "gyro offset != 22");
static_assert(offsetof(struct auto_imu_sample, flags) == 28, "flags offset != 28");

static_assert(sizeof(struct auto_imu_config) == 32, "auto_imu_config must be 32 bytes");
static_assert(offsetof(struct auto_imu_config, rate_hz) == 0, "rate_hz offset != 0");
static_assert(offsetof(struct auto_imu_config, accel_range_idx) == 4, "accel_range_idx offset != 4");
static_assert(offsetof(struct auto_imu_config, gyro_range_idx) == 8, "gyro_range_idx offset != 8");
static_assert(offsetof(struct auto_imu_config, profile) == 12, "profile offset != 12");
static_assert(offsetof(struct auto_imu_config, fault_mask) == 16, "fault_mask offset != 16");
static_assert(offsetof(struct auto_imu_config, noise_level) == 20, "noise_level offset != 20");
static_assert(offsetof(struct auto_imu_config, reserved) == 24, "reserved offset != 24");

static_assert(sizeof(struct auto_imu_client_stats) == 32, "auto_imu_client_stats must be 32 bytes");
static_assert(offsetof(struct auto_imu_client_stats, enqueued) == 0, "enqueued offset != 0");
static_assert(offsetof(struct auto_imu_client_stats, read_samples) == 8, "read_samples offset != 8");
static_assert(offsetof(struct auto_imu_client_stats, overruns) == 16, "overruns offset != 16");
static_assert(offsetof(struct auto_imu_client_stats, fifo_used) == 24, "fifo_used offset != 24");
static_assert(offsetof(struct auto_imu_client_stats, fifo_cap) == 28, "fifo_cap offset != 28");

int main() {
    const std::array<unsigned long, 6> ioctls = {
        AUTO_IMU_IOC_GET_CONFIG,
        AUTO_IMU_IOC_SET_CONFIG,
        AUTO_IMU_IOC_GET_CLIENT_STATS,
        AUTO_IMU_IOC_FLUSH,
        AUTO_IMU_IOC_INJECT_FAULT,
        AUTO_IMU_IOC_RESET_STATS
    };
    for (std::size_t i = 0; i < ioctls.size(); ++i) {
        for (std::size_t j = i + 1; j < ioctls.size(); ++j) {
            if (ioctls[i] == ioctls[j]) return 10;
        }
    }

    const __u32 f = AUTO_IMU_PACK_FLAGS(AUTO_IMU_ACCEL_RANGE_16G,
                                        AUTO_IMU_GYRO_RANGE_2000DPS,
                                        AUTO_IMU_PROFILE_HARD_BRAKE,
                                        AUTO_IMU_SFLAG_FAULT_STUCK);
    if (AUTO_IMU_GET_ACCEL_RANGE(f) != AUTO_IMU_ACCEL_RANGE_16G) return 1;
    if (AUTO_IMU_GET_GYRO_RANGE(f) != AUTO_IMU_GYRO_RANGE_2000DPS) return 2;
    if (AUTO_IMU_GET_PROFILE(f) != AUTO_IMU_PROFILE_HARD_BRAKE) return 3;
    if ((f & AUTO_IMU_SFLAG_FAULT_STUCK) == 0) return 4;
    std::cout << "CPP17_UAPI_ABI_OK sample=" << sizeof(struct auto_imu_sample)
              << " config=" << sizeof(struct auto_imu_config)
              << " stats=" << sizeof(struct auto_imu_client_stats) << "\n";
    return 0;
}
EOF

gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -I"${REPO_ROOT}/include/uapi" \
	"${TMP_DIR}/abi_check.c" -o "${TMP_DIR}/abi_check_c"
"${TMP_DIR}/abi_check_c"

g++ -std=c++17 -Wall -Wextra -Werror -Wpedantic -I"${REPO_ROOT}/include/uapi" \
	"${TMP_DIR}/abi_check.cpp" -o "${TMP_DIR}/abi_check_cpp"
"${TMP_DIR}/abi_check_cpp"
