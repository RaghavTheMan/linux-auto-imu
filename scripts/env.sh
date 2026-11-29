#!/usr/bin/env bash
# Shared space-free Linux/WSL2 build environment helper for linux-auto-imu.
# Source this script from bash scripts; do not hardcode personal host paths here.

AUTO_IMU_REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export AUTO_IMU_REPO_ROOT

# Space-free Linux ext4 build root (safe for Kbuild, Buildroot, and CMake)
export AUTO_IMU_BUILD_DIR="${AUTO_IMU_BUILD_DIR:-$HOME/.cache/linux-auto-imu-build}"
case "${AUTO_IMU_BUILD_DIR}" in
	*[[:space:]]*)
		echo "ERROR: AUTO_IMU_BUILD_DIR must not contain whitespace: '${AUTO_IMU_BUILD_DIR}'" >&2
		return 1 2>/dev/null || exit 1
		;;
esac

export AUTO_IMU_SRC_STAGE="${AUTO_IMU_BUILD_DIR}/src-stage"
export AUTO_IMU_BR_VERSION="${AUTO_IMU_BR_VERSION:-2025.02.20}"
export AUTO_IMU_BR_DIR="${AUTO_IMU_BUILD_DIR}/buildroot-${AUTO_IMU_BR_VERSION}"
export AUTO_IMU_BR_OUT="${AUTO_IMU_BUILD_DIR}/br-out"
export AUTO_IMU_KBUILD_DEBUG="${AUTO_IMU_BUILD_DIR}/kbuild-debug"
export AUTO_IMU_HOST_BUILD="${AUTO_IMU_BUILD_DIR}/host-build"
export AUTO_IMU_SHARE_DIR="${AUTO_IMU_BUILD_DIR}/qemu-share"

# Optional shared Buildroot download cache override (defaults inside build dir)
export BR2_DL_DIR="${BR2_DL_DIR:-${AUTO_IMU_BUILD_DIR}/br-dl}"

# Parallelism
export AUTO_IMU_JOBS="${AUTO_IMU_JOBS:-$(nproc)}"

# Sync repository sources into a space-free ext4 stage directory when needed
auto_imu_stage_sources() {
	mkdir -p "${AUTO_IMU_SRC_STAGE}"
	rsync -a --delete \
		--exclude '.git/' \
		--exclude 'logs/' \
		--exclude 'build/' \
		--exclude '__pycache__/' \
		--exclude '.pytest_cache/' \
		"${AUTO_IMU_REPO_ROOT}/" "${AUTO_IMU_SRC_STAGE}/"
}
