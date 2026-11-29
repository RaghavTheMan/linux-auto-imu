# Top-level ergonomic targets for linux-auto-imu (run inside Linux / WSL2)

.PHONY: check-abi check-hygiene build-all build-driver build-userspace test-host test-qemu-debug test-qemu-perf benchmarks qemu-perf qemu-debug

check-abi:
	bash scripts/check_uapi_abi.sh

check-hygiene:
	bash scripts/check_hygiene.sh

build-all:
	bash scripts/build_all.sh --rootfs-and-kernels

build-driver:
	bash scripts/build_driver.sh

build-userspace:
	bash scripts/build_all.sh --userspace

test-host:
	bash scripts/test_host.sh

test-qemu-debug: check-abi check-hygiene
	pytest -q --tb=short tests/qemu/test_auto_imu_e2e.py --kernel=debug

test-qemu-perf: check-abi check-hygiene
	pytest -q --tb=short tests/qemu/test_auto_imu_e2e.py --kernel=perf -k smoke

benchmarks:
	python3 scripts/run_benchmarks.py

qemu-perf:
	python3 scripts/run_qemu.py --kernel=perf

qemu-debug:
	python3 scripts/run_qemu.py --kernel=debug
