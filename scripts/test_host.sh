#!/usr/bin/env bash
# Build and run host C++17 unit tests under ASan + UBSan (plus non-sanitized zero-alloc test).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/env.sh
source "${SCRIPT_DIR}/env.sh"

auto_imu_stage_sources
mkdir -p "${AUTO_IMU_HOST_BUILD}"

cmake \
	-S "${AUTO_IMU_SRC_STAGE}/userspace" \
	-B "${AUTO_IMU_HOST_BUILD}" \
	-DCMAKE_BUILD_TYPE=RelWithDebInfo \
	-DAUTO_IMU_BUILD_TESTS=ON \
	-DAUTO_IMU_ENABLE_SANITIZERS=ON

cmake --build "${AUTO_IMU_HOST_BUILD}" -j"${AUTO_IMU_JOBS}"

export ASAN_OPTIONS="detect_leaks=1:halt_on_error=1:abort_on_error=1"
export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"

ctest --test-dir "${AUTO_IMU_HOST_BUILD}" --output-on-failure

"${AUTO_IMU_HOST_BUILD}/auto_imu_daemon" --help >/dev/null
"${AUTO_IMU_HOST_BUILD}/auto_imu_stress" --help >/dev/null

echo "HOST_TESTS_OK"
