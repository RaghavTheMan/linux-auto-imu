#!/usr/bin/env bash
set -euo pipefail

TARGET_DIR="$1"
mkdir -p "${TARGET_DIR}/mnt/host"

for f in \
	"${TARGET_DIR}/etc/init.d/S45autoimu-mounts" \
	"${TARGET_DIR}/usr/bin/zgrep"; do
	if [ -f "${f}" ]; then
		chmod 0755 "${f}"
	fi
done
