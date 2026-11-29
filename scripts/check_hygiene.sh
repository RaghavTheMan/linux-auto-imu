#!/usr/bin/env bash
# Repository hygiene checks:
#  1. LF-only line endings on repository text/source files
#  2. Zero hardcoded personal paths or Windows drive letters

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

fail=0

# 1. Check for CRLF in text files (skipping git/build/cache/binary files)
crlf_files=()
while IFS= read -r -d '' f; do
	if [ -s "$f" ] && LC_ALL=C grep -Iq . "$f" && LC_ALL=C grep -q $'\r' "$f"; then
		crlf_files+=("$f")
	fi
done < <(find . \
	\( -path './.git' -o -path './logs' -o -path './build' -o -path './out' \
	   -o -path './__pycache__' -o -path './.pytest_cache' \) -prune \
	-o -type f -print0)

if [ "${#crlf_files[@]}" -gt 0 ]; then
	echo "FAIL: CRLF line endings detected in:"
	printf '  %s\n' "${crlf_files[@]}"
	fail=1
else
	echo "OK: Zero CRLF line endings found"
fi

# 2. Check for generic Windows drive-letter paths and hardcoded host home/mount paths
pat_win_bs='(^|[^A-Za-z0-9_])[A-Za-z]:\\'
pat_win_fs='(^|[^A-Za-z0-9_:/])[A-Za-z]:/[A-Za-z0-9._-]'
pat_mnt='/mnt/[a-z]/'
pat_home='/home/[a-zA-Z0-9._-]+/'
forbidden_re="(${pat_win_bs}|${pat_win_fs}|${pat_mnt}|${pat_home})"

rc=0
hits="$(grep -rnE \
	--exclude-dir=.git --exclude-dir=logs --exclude-dir=build --exclude-dir=out \
	--exclude-dir=__pycache__ --exclude-dir=.pytest_cache \
	--exclude='check_hygiene.sh' \
	"${forbidden_re}" .)" || rc=$?

if [ "${rc}" -gt 1 ]; then
	echo "FAIL: grep error during path hygiene check (exit=${rc})"
	fail=1
elif [ "${rc}" -eq 0 ] && [ -n "${hits}" ]; then
	echo "FAIL: Hardcoded personal/host path pattern detected:"
	echo "${hits}"
	fail=1
else
	echo "OK: Zero hardcoded personal/host paths detected"
fi

if [ "${fail}" -ne 0 ]; then
	exit 1
fi
echo "HYGIENE_OK"
