#!/usr/bin/env bash
# Build out-of-tree auto_imu.ko for both -autoimu-perf and -autoimu-debug kernels,
# install ABI-matched modules into target rootfs, run depmod, and repack rootfs.ext4.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/env.sh
source "${SCRIPT_DIR}/env.sh"

sanitize_path() {
	local clean_path=""
	local entry
	local IFS=':'
	for entry in ${PATH}; do
		case "${entry}" in
			""|*[[:space:]]*)
				continue
				;;
			*)
				if [ -z "${clean_path}" ]; then
					clean_path="${entry}"
				else
					clean_path="${clean_path}:${entry}"
				fi
				;;
		esac
	done
	export PATH="${clean_path}"
}

build_for_kernel() {
	local flavor="$1"
	local kdir="$2"
	local expected_rel="$3"
	local cross_compile="$4"

	if [ ! -f "${kdir}/include/config/kernel.release" ]; then
		echo "ERROR: Kernel build tree missing for '${flavor}' at ${kdir}; run scripts/build_all.sh first." >&2
		exit 1
	fi

	local actual_rel
	actual_rel="$(cat "${kdir}/include/config/kernel.release")"
	if [ "${actual_rel}" != "${expected_rel}" ]; then
		echo "ERROR: Kernel release mismatch in ${kdir}: '${actual_rel}' != '${expected_rel}'" >&2
		exit 1
	fi

	local build_stage="${AUTO_IMU_BUILD_DIR}/driver-build-${flavor}"
	local drv_dir="${build_stage}/driver"
	mkdir -p "${build_stage}/include" "${drv_dir}"
	rsync -a --delete "${AUTO_IMU_SRC_STAGE}/include/" "${build_stage}/include/"
	rsync -a --delete "${AUTO_IMU_SRC_STAGE}/driver/" "${drv_dir}/"

	echo "=== Building auto_imu.ko for ${expected_rel} ==="
	make -C "${kdir}" \
		M="${drv_dir}" \
		ARCH=arm64 \
		CROSS_COMPILE="${cross_compile}" \
		-j"${AUTO_IMU_JOBS}" \
		modules

	local ko_path="${drv_dir}/auto_imu.ko"
	if [ ! -f "${ko_path}" ]; then
		echo "ERROR: Missing built module at ${ko_path}" >&2
		exit 1
	fi

	local vermagic_line
	vermagic_line="$(strings "${ko_path}" | grep '^vermagic=' | head -n 1 || true)"
	echo "Built ${flavor} module: ${vermagic_line}"
	case "${vermagic_line}" in
		"vermagic=${expected_rel} "*)
			;;
		*)
			echo "ERROR: Unexpected vermagic '${vermagic_line}' (expected prefix 'vermagic=${expected_rel} ')" >&2
			exit 1
			;;
	esac

	rm -f "${AUTO_IMU_BR_OUT}/target/lib/modules/${expected_rel}/updates/auto_imu.ko"
	make -C "${kdir}" \
		M="${drv_dir}" \
		ARCH=arm64 \
		CROSS_COMPILE="${cross_compile}" \
		INSTALL_MOD_PATH="${AUTO_IMU_BR_OUT}/target" \
		INSTALL_MOD_DIR=extra \
		modules_install

	local installed_ko="${AUTO_IMU_BR_OUT}/target/lib/modules/${expected_rel}/extra/auto_imu.ko"
	if [ ! -f "${installed_ko}" ]; then
		echo "ERROR: Expected installed module not found at ${installed_ko}" >&2
		exit 1
	fi
}

sanitize_path
auto_imu_stage_sources

CROSS_COMPILE_BIN="${AUTO_IMU_BR_OUT}/host/bin/aarch64-linux-"
if [ ! -x "${CROSS_COMPILE_BIN}gcc" ]; then
	echo "ERROR: Missing cross compiler at ${CROSS_COMPILE_BIN}gcc; run scripts/build_all.sh first." >&2
	exit 1
fi

PERF_KDIR="${AUTO_IMU_BR_OUT}/build/linux-6.12.27"
DEBUG_KDIR="${AUTO_IMU_KBUILD_DEBUG}"

build_for_kernel "perf" "${PERF_KDIR}" "6.12.27-autoimu-perf" "${CROSS_COMPILE_BIN}"
build_for_kernel "debug" "${DEBUG_KDIR}" "6.12.27-autoimu-debug" "${CROSS_COMPILE_BIN}"

bash "${SCRIPT_DIR}/build_all.sh" --rootfs

echo ""
echo "=== Installed auto_imu.ko modules ==="
ls -lh \
	"${AUTO_IMU_BR_OUT}/target/lib/modules/6.12.27-autoimu-perf/extra/auto_imu.ko" \
	"${AUTO_IMU_BR_OUT}/target/lib/modules/6.12.27-autoimu-debug/extra/auto_imu.ko"
echo "BUILD_DRIVER_OK"
