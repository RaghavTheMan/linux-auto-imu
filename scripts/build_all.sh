#!/usr/bin/env bash
# Build shared ARM64 Buildroot rootfs plus -autoimu-perf and -autoimu-debug Linux 6.12.27 kernels.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/env.sh
source "${SCRIPT_DIR}/env.sh"

usage() {
	cat <<'EOF'
Usage: build_all.sh [OPTIONS]

Options:
  --rootfs-and-kernels   Build Buildroot rootfs, -autoimu-perf kernel, and -autoimu-debug kernel (default)
  --perf-kernel          Rebuild -autoimu-perf kernel and repack rootfs
  --debug-kernel         Rebuild -autoimu-debug kernel and repack rootfs
  --rootfs               Run depmod and repack shared rootfs.ext4
  --userspace            Rebuild auto-imu-tools userspace package (if enabled) and repack rootfs
  -h, --help             Show this help message
EOF
}

DO_PERF=0
DO_DEBUG=0
DO_ROOTFS=0
DO_USERSPACE=0

if [ "$#" -eq 0 ]; then
	DO_PERF=1
	DO_DEBUG=1
	DO_ROOTFS=1
else
	while [ "$#" -gt 0 ]; do
		case "$1" in
			--rootfs-and-kernels)
				DO_PERF=1
				DO_DEBUG=1
				DO_ROOTFS=1
				;;
			--perf-kernel)
				DO_PERF=1
				DO_ROOTFS=1
				;;
			--debug-kernel)
				DO_DEBUG=1
				DO_ROOTFS=1
				;;
			--rootfs)
				DO_ROOTFS=1
				;;
			--userspace)
				DO_USERSPACE=1
				DO_ROOTFS=1
				;;
			-h|--help)
				usage
				exit 0
				;;
			*)
				echo "ERROR: Unknown option '$1'" >&2
				usage >&2
				exit 2
				;;
		esac
		shift
	done
fi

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

assert_kconfig_symbols() {
	local cfg_file="$1"
	shift
	local sym
	for sym in "$@"; do
		if ! grep -qx "${sym}" "${cfg_file}"; then
			echo "ERROR: Expected '${sym}' in ${cfg_file}" >&2
			exit 1
		fi
	done
}

ensure_buildroot_tree() {
	mkdir -p "${AUTO_IMU_BUILD_DIR}" "${BR2_DL_DIR}"
	if [ ! -f "${AUTO_IMU_BR_DIR}/Makefile" ]; then
		local br_tar="${BR2_DL_DIR}/buildroot-${AUTO_IMU_BR_VERSION}.tar.xz"
		if [ ! -f "${br_tar}" ]; then
			echo "Downloading Buildroot ${AUTO_IMU_BR_VERSION} into ${br_tar}..."
			curl -fSL "https://buildroot.org/downloads/buildroot-${AUTO_IMU_BR_VERSION}.tar.xz" -o "${br_tar}.tmp"
			mv "${br_tar}.tmp" "${br_tar}"
		fi
		echo "Extracting Buildroot ${AUTO_IMU_BR_VERSION} into ${AUTO_IMU_BUILD_DIR}..."
		tar -xf "${br_tar}" -C "${AUTO_IMU_BUILD_DIR}"
	fi
}

br_make() {
	make -C "${AUTO_IMU_BR_DIR}" \
		O="${AUTO_IMU_BR_OUT}" \
		BR2_EXTERNAL="${AUTO_IMU_SRC_STAGE}/buildroot-external" \
		BR2_DL_DIR="${BR2_DL_DIR}" \
		BR2_JLEVEL="${AUTO_IMU_JOBS}" \
		"$@"
}

configure_buildroot_if_needed() {
	local defconfig_src="${AUTO_IMU_SRC_STAGE}/buildroot-external/configs/auto_imu_aarch64_defconfig"
	local stamp_file="${AUTO_IMU_BR_OUT}/.auto_imu_defconfig.sha256"
	local cur_hash
	cur_hash="$(sha256sum "${defconfig_src}" | awk '{print $1}')"

	mkdir -p "${AUTO_IMU_BR_OUT}"
	if [ ! -f "${AUTO_IMU_BR_OUT}/.config" ] || [ ! -f "${stamp_file}" ] || [ "$(cat "${stamp_file}")" != "${cur_hash}" ]; then
		echo "Configuring Buildroot (auto_imu_aarch64_defconfig)..."
		br_make auto_imu_aarch64_defconfig
		echo "${cur_hash}" > "${stamp_file}"
	fi
}

build_perf_and_base_rootfs() {
	echo "=== Building Buildroot shared rootfs & -autoimu-perf kernel ==="
	if [ "${DO_DEBUG}" -eq 1 ] || [ ! -f "${AUTO_IMU_BR_OUT}/images/rootfs.ext4" ]; then
		br_make
	else
		br_make linux-reconfigure
		br_make
	fi

	local perf_kdir="${AUTO_IMU_BR_OUT}/build/linux-6.12.27"
	local perf_rel
	perf_rel="$(cat "${perf_kdir}/include/config/kernel.release")"
	if [ "${perf_rel}" != "6.12.27-autoimu-perf" ]; then
		echo "ERROR: Unexpected perf kernel.release '${perf_rel}' (expected '6.12.27-autoimu-perf')" >&2
		exit 1
	fi
	assert_kconfig_symbols "${perf_kdir}/.config" \
		"CONFIG_LOCALVERSION=\"-autoimu-perf\"" \
		"CONFIG_NET_9P_VIRTIO=y" \
		"CONFIG_9P_FS=y" \
		"CONFIG_IKCONFIG_PROC=y" \
		"CONFIG_PREEMPT=y" \
		"CONFIG_FTRACE=y"

	cp -f "${AUTO_IMU_BR_OUT}/images/Image" "${AUTO_IMU_BR_OUT}/images/Image-perf"
	echo "OK: Built ${AUTO_IMU_BR_OUT}/images/Image-perf (${perf_rel})"
}

build_debug_kernel() {
	echo "=== Building -autoimu-debug kernel (lockdep + KASAN outline) ==="
	local linux_tar="${BR2_DL_DIR}/linux/linux-6.12.27.tar.xz"
	if [ ! -f "${linux_tar}" ]; then
		br_make linux-source
	fi

	if [ ! -f "${AUTO_IMU_KBUILD_DEBUG}/Makefile" ]; then
		mkdir -p "${AUTO_IMU_KBUILD_DEBUG}"
		echo "Extracting Linux 6.12.27 source into ${AUTO_IMU_KBUILD_DEBUG}..."
		tar -xf "${linux_tar}" --strip-components=1 -C "${AUTO_IMU_KBUILD_DEBUG}"
	fi

	local cross_compile="${AUTO_IMU_BR_OUT}/host/bin/aarch64-linux-"
	if [ ! -x "${cross_compile}gcc" ]; then
		echo "ERROR: Missing cross compiler at ${cross_compile}gcc; run full build first." >&2
		exit 1
	fi

	local base_cfg="${AUTO_IMU_BR_DIR}/board/qemu/aarch64-virt/linux.config"
	local debug_frag="${AUTO_IMU_SRC_STAGE}/buildroot-external/board/auto-imu/linux-debug.fragment"
	cp -f "${base_cfg}" "${AUTO_IMU_KBUILD_DEBUG}/.config"

	"${AUTO_IMU_KBUILD_DEBUG}/scripts/kconfig/merge_config.sh" \
		-m -O "${AUTO_IMU_KBUILD_DEBUG}" \
		"${AUTO_IMU_KBUILD_DEBUG}/.config" \
		"${debug_frag}"

	make -C "${AUTO_IMU_KBUILD_DEBUG}" \
		ARCH=arm64 \
		CROSS_COMPILE="${cross_compile}" \
		olddefconfig

	make -C "${AUTO_IMU_KBUILD_DEBUG}" \
		ARCH=arm64 \
		CROSS_COMPILE="${cross_compile}" \
		-j"${AUTO_IMU_JOBS}" \
		Image modules

	local debug_rel
	debug_rel="$(cat "${AUTO_IMU_KBUILD_DEBUG}/include/config/kernel.release")"
	if [ "${debug_rel}" != "6.12.27-autoimu-debug" ]; then
		echo "ERROR: Unexpected debug kernel.release '${debug_rel}' (expected '6.12.27-autoimu-debug')" >&2
		exit 1
	fi
	assert_kconfig_symbols "${AUTO_IMU_KBUILD_DEBUG}/.config" \
		"CONFIG_LOCALVERSION=\"-autoimu-debug\"" \
		"CONFIG_PROVE_LOCKING=y" \
		"CONFIG_KASAN=y" \
		"CONFIG_KASAN_OUTLINE=y" \
		"CONFIG_DEBUG_ATOMIC_SLEEP=y" \
		"CONFIG_NET_9P_VIRTIO=y" \
		"CONFIG_9P_FS=y" \
		"CONFIG_IKCONFIG_PROC=y"

	mkdir -p "${AUTO_IMU_BR_OUT}/images"
	cp -f "${AUTO_IMU_KBUILD_DEBUG}/arch/arm64/boot/Image" "${AUTO_IMU_BR_OUT}/images/Image-debug"

	make -C "${AUTO_IMU_KBUILD_DEBUG}" \
		ARCH=arm64 \
		CROSS_COMPILE="${cross_compile}" \
		INSTALL_MOD_PATH="${AUTO_IMU_BR_OUT}/target" \
		modules_install

	echo "OK: Built ${AUTO_IMU_BR_OUT}/images/Image-debug (${debug_rel})"
}

build_userspace_pkg() {
	echo "=== Building userspace package (auto-imu-tools) ==="
	if grep -q '^BR2_PACKAGE_AUTO_IMU_TOOLS=y' "${AUTO_IMU_BR_OUT}/.config" 2>/dev/null; then
		br_make auto-imu-tools-dirclean
		br_make auto-imu-tools
	else
		echo "ERROR: BR2_PACKAGE_AUTO_IMU_TOOLS is not enabled in ${AUTO_IMU_BR_OUT}/.config" >&2
		exit 1
	fi
}

finalize_rootfs() {
	echo "=== Running depmod and repacking shared rootfs.ext4 ==="
	local krel
	for krel in 6.12.27-autoimu-perf 6.12.27-autoimu-debug; do
		local mod_dir="${AUTO_IMU_BR_OUT}/target/lib/modules/${krel}"
		if [ -d "${mod_dir}" ]; then
			rm -f "${mod_dir}/build" "${mod_dir}/source"
		fi
	done

	local depmod_bin="${AUTO_IMU_BR_OUT}/host/sbin/depmod"
	if [ ! -x "${depmod_bin}" ]; then
		depmod_bin="$(command -v depmod || echo /sbin/depmod)"
	fi
	if [ -x "${depmod_bin}" ]; then
		for krel in 6.12.27-autoimu-perf 6.12.27-autoimu-debug; do
			if [ -d "${AUTO_IMU_BR_OUT}/target/lib/modules/${krel}" ]; then
				"${depmod_bin}" -a -b "${AUTO_IMU_BR_OUT}/target" "${krel}"
			fi
		done
	fi

	br_make rootfs-ext2
}

print_summary() {
	echo ""
	echo "=== Build Artifacts Summary ==="
	ls -lh \
		"${AUTO_IMU_BR_OUT}/images/Image-perf" \
		"${AUTO_IMU_BR_OUT}/images/Image-debug" \
		"${AUTO_IMU_BR_OUT}/images/rootfs.ext4" 2>/dev/null || true
}

sanitize_path
auto_imu_stage_sources
ensure_buildroot_tree
configure_buildroot_if_needed

if [ "${DO_PERF}" -eq 1 ]; then
	build_perf_and_base_rootfs
fi

if [ "${DO_DEBUG}" -eq 1 ]; then
	build_debug_kernel
fi

if [ "${DO_USERSPACE}" -eq 1 ]; then
	build_userspace_pkg
fi

if [ "${DO_ROOTFS}" -eq 1 ]; then
	finalize_rootfs
fi

print_summary
echo "BUILD_ALL_OK"
