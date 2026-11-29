#!/usr/bin/env python3
"""QEMU ARM64 E2E, concurrency stress, unbind-while-open, and OF probe tests."""

from __future__ import annotations

import errno
import json
import pathlib
import shutil
import subprocess

import pytest

import run_qemu
from conftest import (
    DMESG_BOOT_FATAL_RE,
    DMESG_RUNTIME_SPLAT_RE,
    QemuTestGuest,
    audit_dmesg_text,
)

SYSFS_CLASS_DIR = "/sys/class/auto_imu/auto_imu"
SYSFS_DRIVER_DIR = "/sys/bus/platform/drivers/auto_imu"
SYSFS_PLATFORM_DEV = "/sys/bus/platform/devices/auto_imu"
DEV_PATH = "/dev/auto_imu"


def _find_dtc(build_dir: pathlib.Path) -> pathlib.Path | None:
    which_dtc = shutil.which("dtc")
    if which_dtc:
        return pathlib.Path(which_dtc)
    candidates = [
        build_dir / "br-out" / "host" / "bin" / "dtc",
        build_dir / "kbuild-debug" / "scripts" / "dtc" / "dtc",
        build_dir / "kbuild-perf" / "scripts" / "dtc" / "dtc",
    ]
    for cand in candidates:
        if cand.is_file():
            return cand
    return None


def test_smoke_kernel_module_and_streaming(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    uname_r = guest.run("uname -r").stdout.strip()
    assert uname_r.endswith(f"-autoimu-{guest.kernel}"), uname_r

    if guest.kernel == "debug":
        cfg_lines = guest.run(
            "zgrep -E '^CONFIG_(PROVE_LOCKING|KASAN)=' /proc/config.gz"
        ).stdout
        assert "CONFIG_PROVE_LOCKING=y" in cfg_lines
        assert "CONFIG_KASAN=y" in cfg_lines

    guest.run("modprobe auto_imu")
    guest.run(
        f"[ -c {DEV_PATH} ] && [ -d {SYSFS_PLATFORM_DEV} ] && [ -d {SYSFS_CLASS_DIR} ]"
    )

    expected_attrs = (
        "rate_hz",
        "accel_range",
        "gyro_range",
        "profile",
        "noise_level",
        "fault_mask",
        "active_clients",
        "streaming",
        "total_samples",
        "total_overruns",
        "seq",
    )
    for attr in expected_attrs:
        guest.run(f"[ -e {SYSFS_CLASS_DIR}/{attr} ]")

    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/rate_hz") == "200"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/accel_range") == "1"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/gyro_range") == "1"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/profile") == "idle"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/noise_level") == "5"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/fault_mask") == "0x0"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/active_clients") == "0"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/streaming") == "0"

    data = guest.run_json(
        "auto_imu_daemon --filter=kalman --rate=100 --duration=1.5 "
        "--json-out=/tmp/smoke.json --quiet",
        "/tmp/smoke.json",
    )

    assert data["filter"] == "kalman"
    assert data["device_removed"] is False
    assert data["config"]["rate_hz"] == 100
    assert data["samples_processed"] >= 50
    assert data["faults"]["seq_gap_events"] == 0
    assert data["faults"]["non_monotonic_seq_events"] == 0
    assert data["client_stats"]["available"] is True
    assert data["client_stats"]["overruns"] == 0
    assert data["attitude"]["kalman_positive_definite"] is True
    assert abs(data["attitude"]["roll_deg"]) < 5.0
    assert abs(data["attitude"]["pitch_deg"]) < 5.0
    assert data["latency_us"]["count"] == data["samples_processed"]

    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/active_clients") == "0"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/streaming") == "0"
    assert int(guest.read_sysfs(f"{SYSFS_CLASS_DIR}/total_samples")) >= data["samples_processed"]
    assert int(guest.read_sysfs(f"{SYSFS_CLASS_DIR}/seq")) >= data["last_seq"]

    guest.run("rmmod auto_imu")
    guest.run(f"[ ! -e {DEV_PATH} ]")


def test_sysfs_configuration_and_validation(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")

    guest.run(
        f"printf '100' > {SYSFS_CLASS_DIR}/rate_hz && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/rate_hz)\" = '100' ] && "
        f"printf '500' > {SYSFS_CLASS_DIR}/rate_hz && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/rate_hz)\" = '500' ]"
    )
    guest.run(
        f"printf '0' > {SYSFS_CLASS_DIR}/accel_range && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/accel_range)\" = '0' ] && "
        f"printf '3' > {SYSFS_CLASS_DIR}/accel_range && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/accel_range)\" = '3' ]"
    )
    guest.run(
        f"printf '0' > {SYSFS_CLASS_DIR}/gyro_range && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/gyro_range)\" = '0' ] && "
        f"printf '3' > {SYSFS_CLASS_DIR}/gyro_range && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/gyro_range)\" = '3' ]"
    )
    guest.run(
        f"printf 'cornering' > {SYSFS_CLASS_DIR}/profile && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/profile)\" = 'cornering' ] && "
        f"printf '4' > {SYSFS_CLASS_DIR}/profile && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/profile)\" = 'hard_brake' ]"
    )
    guest.run(
        f"printf '0' > {SYSFS_CLASS_DIR}/noise_level && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/noise_level)\" = '0' ] && "
        f"printf '25' > {SYSFS_CLASS_DIR}/noise_level && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/noise_level)\" = '25' ]"
    )
    guest.run(
        f"printf '0x1' > {SYSFS_CLASS_DIR}/fault_mask && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/fault_mask)\" = '0x1' ] && "
        f"printf '0x0' > {SYSFS_CLASS_DIR}/fault_mask && "
        f"[ \"$(cat {SYSFS_CLASS_DIR}/fault_mask)\" = '0x0' ]"
    )

    invalid_writes = [
        ("rate_hz", "10"),
        ("rate_hz", "5000"),
        ("accel_range", "9"),
        ("gyro_range", "9"),
        ("profile", "bogus"),
        ("noise_level", "101"),
        ("fault_mask", "0xff"),
    ]
    for attr, bad_val in invalid_writes:
        res = guest.run(
            f"printf '%s' '{bad_val}' > {SYSFS_CLASS_DIR}/{attr} 2>/dev/null",
            check=False,
        )
        assert res.returncode != 0, f"Invalid write {attr}={bad_val} unexpectedly succeeded"

    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/rate_hz") == "500"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/accel_range") == "3"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/gyro_range") == "3"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/profile") == "hard_brake"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/noise_level") == "25"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/fault_mask") == "0x0"

    short_read = guest.run(
        f"dd if={DEV_PATH} bs=16 count=1 of=/dev/null 2>/dev/null",
        check=False,
    )
    assert short_read.returncode != 0


def test_fusion_profiles_kalman_and_complementary(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")

    for filt in ("kalman", "complementary"):
        idle = guest.run_json(
            f"auto_imu_daemon --filter={filt} --profile=idle --rate=100 "
            "--noise=2 --max-samples=80 --json-out=/tmp/prof_idle.json --quiet",
            "/tmp/prof_idle.json",
        )
        assert idle["samples_processed"] == 80
        assert idle["faults"]["seq_gap_events"] == 0
        assert idle["client_stats"]["overruns"] == 0
        assert abs(idle["attitude"]["roll_deg"]) < 5.0
        assert abs(idle["attitude"]["pitch_deg"]) < 5.0

    accel = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=const_accel --rate=100 "
        "--noise=2 --max-samples=100 --json-out=/tmp/prof_accel.json --quiet",
        "/tmp/prof_accel.json",
    )
    assert accel["samples_processed"] == 100
    assert accel["attitude"]["kalman_positive_definite"] is True
    assert accel["attitude"]["pitch_deg"] < -8.0

    brake = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=hard_brake --rate=100 "
        "--noise=2 --max-samples=100 --json-out=/tmp/prof_brake.json --quiet",
        "/tmp/prof_brake.json",
    )
    assert brake["samples_processed"] == 100
    assert brake["attitude"]["kalman_positive_definite"] is True
    assert brake["attitude"]["pitch_deg"] > 15.0

    corner = guest.run_json(
        "auto_imu_daemon --filter=complementary --profile=cornering --rate=100 "
        "--noise=2 --max-samples=220 --json-out=/tmp/prof_corner.json --quiet",
        "/tmp/prof_corner.json",
    )
    assert corner["samples_processed"] == 220
    assert (corner["attitude"]["max_roll_deg"] - corner["attitude"]["min_roll_deg"]) > 10.0

    vib = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=vibration --rate=100 "
        "--noise=5 --max-samples=80 --json-out=/tmp/prof_vib.json --quiet",
        "/tmp/prof_vib.json",
    )
    assert vib["samples_processed"] == 80
    assert vib["attitude"]["kalman_positive_definite"] is True
    assert vib["faults"]["saturation_samples"] == 0
    assert vib["faults"]["stuck_samples"] == 0
    assert vib["faults"]["impact_samples"] == 0


def test_fault_injection_saturation_stuck_and_high_g(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")

    sat = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=idle --fault=saturation "
        "--rate=100 --max-samples=60 --json-out=/tmp/fault_sat.json --quiet",
        "/tmp/fault_sat.json",
    )
    assert sat["samples_processed"] == 60
    assert sat["faults"]["saturation_samples"] == 60
    assert sat["faults"]["kernel_flag_sat_samples"] == 60
    assert sat["faults"]["kernel_flag_clipped_samples"] == 60

    stuck = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=vibration --fault=stuck "
        "--rate=100 --noise=10 --max-samples=60 --json-out=/tmp/fault_stuck.json --quiet",
        "/tmp/fault_stuck.json",
    )
    assert stuck["samples_processed"] == 60
    assert stuck["faults"]["stuck_samples"] >= 40
    assert stuck["faults"]["kernel_flag_stuck_samples"] == 60

    impact = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=idle --accel-range=16 "
        "--fault=high_g --rate=100 --noise=2 --max-samples=60 "
        "--json-out=/tmp/fault_impact.json --quiet",
        "/tmp/fault_impact.json",
    )
    assert impact["samples_processed"] == 60
    assert impact["faults"]["impact_samples"] == 60
    assert impact["faults"]["kernel_flag_impact_samples"] == 60
    assert impact["faults"]["saturation_samples"] == 0

    clean = guest.run_json(
        "auto_imu_daemon --filter=kalman --profile=idle --accel-range=4 "
        "--fault=none --rate=100 --noise=5 --max-samples=40 "
        "--json-out=/tmp/fault_none.json --quiet",
        "/tmp/fault_none.json",
    )
    assert clean["samples_processed"] == 40
    assert clean["faults"]["saturation_samples"] == 0
    assert clean["faults"]["stuck_samples"] == 0
    assert clean["faults"]["impact_samples"] == 0
    assert clean["faults"]["kernel_flag_sat_samples"] == 0
    assert clean["faults"]["kernel_flag_stuck_samples"] == 0
    assert clean["faults"]["kernel_flag_impact_samples"] == 0


def test_fanout_16_client_cap_and_17th_ebusy(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")

    data = guest.run_json(
        "auto_imu_stress --mode=multi-reader --readers=17 --rate=100 "
        "--duration=1.5 --json-out=/tmp/fanout17.json",
        "/tmp/fanout17.json",
    )

    assert data["readers_requested"] == 17
    assert data["readers_opened"] == 16
    assert data["ebusy_count"] == 1

    opened_readers = [r for r in data["per_reader"] if r["opened"]]
    rejected_readers = [r for r in data["per_reader"] if not r["opened"]]
    assert len(opened_readers) == 16
    assert len(rejected_readers) == 1
    assert rejected_readers[0]["open_errno"] == errno.EBUSY

    for r in opened_readers:
        assert r["samples_read"] > 0
        assert r["non_monotonic"] == 0
        assert r["read_errno"] == 0

    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/active_clients") == "0"
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/streaming") == "0"


def test_slow_consumer_drop_newest_overrun_isolation(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")
    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/total_overruns") == "0"

    data = guest.run_json(
        "auto_imu_stress --mode=slow-consumer --rate=200 --fast-readers=2 "
        "--sleep-ms=300 --slow-batch=2 --duration=6.0 --json-out=/tmp/slow_iso.json",
        "/tmp/slow_iso.json",
    )

    assert data["drop_newest_verified"] is True
    slow = data["slow_client"]
    assert slow["opened"] is True
    assert slow["fifo_cap"] == 512
    assert slow["overruns"] > 0
    assert slow["samples_read"] > 0
    assert slow["non_monotonic"] == 0

    fast = data["fast_clients"]
    assert fast["count"] == 2
    assert fast["total_samples"] > 0
    assert fast["total_overruns"] == 0
    assert fast["total_seq_gaps"] == 0
    for client in fast["clients"]:
        assert client["opened"] is True
        assert client["overruns"] == 0
        assert client["seq_gaps"] == 0
        assert client["non_monotonic"] == 0
        assert client["samples_read"] > 0

    sysfs_overruns = int(guest.read_sysfs(f"{SYSFS_CLASS_DIR}/total_overruns"))
    assert sysfs_overruns >= slow["overruns"] > 0


def test_multiprocess_concurrent_read_ioctl_sysfs_stress(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")

    script = f"""
set -e
auto_imu_stress --mode=ioctl-storm --readers=4 --ioctl-threads=3 --max-rate=150 --duration=3.0 --json-out=/tmp/mp_storm.json &
p1=$!
auto_imu_daemon --filter=kalman --duration=3.0 --json-out=/tmp/mp_daemon.json --quiet &
p2=$!
(
  i=0
  while [ "$i" -lt 45 ]; do
    cat {SYSFS_CLASS_DIR}/active_clients >/dev/null
    cat {SYSFS_CLASS_DIR}/streaming >/dev/null
    cat {SYSFS_CLASS_DIR}/total_samples >/dev/null
    cat {SYSFS_CLASS_DIR}/total_overruns >/dev/null
    cat {SYSFS_CLASS_DIR}/seq >/dev/null
    prof=$((i % 5))
    noise=$(( (i * 3) % 101 ))
    ar=$((i % 4))
    gr=$((i % 4))
    printf '%s' "$prof" > {SYSFS_CLASS_DIR}/profile
    printf '%s' "$noise" > {SYSFS_CLASS_DIR}/noise_level
    printf '%s' "$ar" > {SYSFS_CLASS_DIR}/accel_range
    printf '%s' "$gr" > {SYSFS_CLASS_DIR}/gyro_range
    if printf '99999' > {SYSFS_CLASS_DIR}/rate_hz 2>/dev/null; then
      exit 91
    fi
    usleep 50000
    i=$((i + 1))
  done
) &
p3=$!
rc1=0; wait "$p1" || rc1=$?
rc2=0; wait "$p2" || rc2=$?
rc3=0; wait "$p3" || rc3=$?
printf 'RC:%d:%d:%d\\n' "$rc1" "$rc2" "$rc3"
[ "$rc1" -eq 0 ] && [ "$rc2" -eq 0 ] && [ "$rc3" -eq 0 ]
"""
    res = guest.run(script)
    assert "RC:0:0:0" in res.stdout

    storm = json.loads(guest.run("cat /tmp/mp_storm.json").stdout)
    daemon = json.loads(guest.run("cat /tmp/mp_daemon.json").stdout)

    assert storm["ioctl_errors"] == 0
    assert storm["ioctl_ops"] > 0
    assert storm["invalid_ioctl_rejected"] > 0
    assert storm["samples_read"] > 0

    assert daemon["samples_processed"] > 0
    assert daemon["faults"]["non_monotonic_seq_events"] == 0
    assert daemon["attitude"]["kalman_positive_definite"] is True

    assert guest.read_sysfs(f"{SYSFS_CLASS_DIR}/active_clients") == "0"


def test_modprobe_rmmod_20x_lifecycle_stress(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    script = f"""
set -e
i=1
while [ "$i" -le 20 ]; do
  modprobe auto_imu
  [ -c {DEV_PATH} ]
  [ -e {SYSFS_CLASS_DIR}/rate_hz ]
  auto_imu_daemon --rate=100 --max-samples=8 --json-out=/tmp/lc.json --quiet
  rmmod auto_imu
  [ ! -e {DEV_PATH} ]
  i=$((i + 1))
done
echo LIFECYCLE_20_OK
"""
    res = guest.run(script, timeout=180.0)
    assert "LIFECYCLE_20_OK" in res.stdout


def test_sysfs_unbind_while_open_epoll_and_blocking_read(clean_module: QemuTestGuest) -> None:
    guest = clean_module
    guest.run("modprobe auto_imu")

    # Sub-case A: client waiting in epoll_wait while sysfs unbind triggers
    script_epoll = f"""
set -e
rm -f /tmp/hold_epoll.ready /tmp/hold_epoll.json
auto_imu_stress --mode=hold-open --wait-mode=epoll --rate=100 --warmup-samples=5 --timeout=15 --ready-file=/tmp/hold_epoll.ready --json-out=/tmp/hold_epoll.json &
pid=$!
tries=0
while [ ! -f /tmp/hold_epoll.ready ] && [ "$tries" -lt 200 ]; do
  usleep 50000
  tries=$((tries + 1))
done
if [ ! -f /tmp/hold_epoll.ready ]; then
  kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  echo "TIMEOUT_WAIT_READY_EPOLL"
  exit 1
fi
[ "$(cat {SYSFS_CLASS_DIR}/active_clients)" = "1" ]
printf '%s' auto_imu > {SYSFS_DRIVER_DIR}/unbind
wait "$pid"
[ ! -e {DEV_PATH} ]
"""
    guest.run(script_epoll)
    hold_epoll = json.loads(guest.run("cat /tmp/hold_epoll.json").stdout)
    assert hold_epoll["timed_out"] is False
    assert hold_epoll["warmup_samples"] >= 5
    assert hold_epoll["epoll_hup"] is True
    assert hold_epoll["epoll_err"] is True
    assert hold_epoll["read_enodev"] is True
    assert hold_epoll["read_errno"] == errno.ENODEV
    assert hold_epoll["post_unbind_ioctl_enodev"] is True
    assert hold_epoll["post_unbind_ioctl_errno"] == errno.ENODEV

    # Live re-bind restores /dev/auto_imu cleanly
    guest.run(f"printf '%s' auto_imu > {SYSFS_DRIVER_DIR}/bind")
    guest.run(f"[ -c {DEV_PATH} ]")

    # Sub-case B: client blocked inside read(2) while sysfs unbind triggers
    script_block = f"""
set -e
rm -f /tmp/hold_block.ready /tmp/hold_block.json
auto_imu_stress --mode=hold-open --wait-mode=blocking-read --rate=100 --warmup-samples=5 --timeout=15 --ready-file=/tmp/hold_block.ready --json-out=/tmp/hold_block.json &
pid=$!
tries=0
while [ ! -f /tmp/hold_block.ready ] && [ "$tries" -lt 200 ]; do
  usleep 50000
  tries=$((tries + 1))
done
if [ ! -f /tmp/hold_block.ready ]; then
  kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  echo "TIMEOUT_WAIT_READY_BLOCK"
  exit 1
fi
printf '%s' auto_imu > {SYSFS_DRIVER_DIR}/unbind
wait "$pid"
[ ! -e {DEV_PATH} ]
"""
    guest.run(script_block)
    hold_block = json.loads(guest.run("cat /tmp/hold_block.json").stdout)
    assert hold_block["timed_out"] is False
    assert hold_block["warmup_samples"] >= 5
    assert hold_block["read_enodev"] is True
    assert hold_block["read_errno"] == errno.ENODEV
    assert hold_block["post_unbind_ioctl_enodev"] is True
    assert hold_block["post_unbind_ioctl_errno"] == errno.ENODEV

    # Clean rmmod while platform device is already unbound
    guest.run("rmmod auto_imu")


def test_of_device_tree_probe_create_virtual_dev_0(
    request: pytest.FixtureRequest, tmp_path: pathlib.Path
) -> None:
    kernel: str = request.config.getoption("--kernel")
    verbose: bool = request.config.getoption("--qemu-verbose")
    build_dir = run_qemu.default_build_dir()
    share_dir = run_qemu.default_share_dir(build_dir)
    rootfs_path = build_dir / "br-out" / "images" / "rootfs.ext4"

    dtc = _find_dtc(build_dir)
    if dtc is None:
        pytest.skip("dtc compiler not found; skipping optional OF DTB probe test")

    base_dtb = tmp_path / "virt.dtb"
    base_dts = tmp_path / "virt.dts"
    patched_dtb = tmp_path / "virt-patched.dtb"

    run_qemu.dump_virt_dtb(
        out_dtb=base_dtb,
        rootfs_path=rootfs_path,
        share_dir=share_dir,
    )

    subprocess.run(
        [str(dtc), "-q", "-I", "dtb", "-O", "dts", "-o", str(base_dts), str(base_dtb)],
        check=True,
    )

    overlay_dts = """
/ {
	auto-imu {
		compatible = "autoimu,virtual-imu-v1";
		autoimu,default-rate-hz = <125>;
		autoimu,accel-range = <2>;
		autoimu,gyro-range = <2>;
		autoimu,default-profile = <1>;
		autoimu,noise-level = <3>;
		status = "okay";
	};
};
"""
    base_dts.write_text(
        base_dts.read_text(encoding="utf-8") + overlay_dts,
        encoding="utf-8",
        newline="\n",
    )

    subprocess.run(
        [
            str(dtc),
            "-q",
            "-I",
            "dts",
            "-O",
            "dtb",
            "-p",
            "4096",
            "-o",
            str(patched_dtb),
            str(base_dts),
        ],
        check=True,
    )

    guest_cmd = f"""
set -e
dmesg -c > /tmp/of_boot_dmesg.txt
grep -F 'autoimu,virtual-imu-v1' /proc/device-tree/auto-imu/compatible >/dev/null
modprobe auto_imu create_virtual_dev=0
[ -c {DEV_PATH} ]
[ -d /sys/bus/platform/devices/auto-imu ]
[ -e /sys/bus/platform/devices/auto-imu/of_node ]
[ ! -e {SYSFS_PLATFORM_DEV} ]
[ "$(cat {SYSFS_CLASS_DIR}/rate_hz)" = "125" ]
[ "$(cat {SYSFS_CLASS_DIR}/accel_range)" = "2" ]
[ "$(cat {SYSFS_CLASS_DIR}/gyro_range)" = "2" ]
[ "$(cat {SYSFS_CLASS_DIR}/profile)" = "const_accel" ]
[ "$(cat {SYSFS_CLASS_DIR}/noise_level)" = "3" ]
auto_imu_daemon --max-samples=40 --json-out=/tmp/of_probe.json --quiet
rmmod auto_imu
[ ! -e {DEV_PATH} ]
dmesg -c > /tmp/of_runtime_dmesg.txt
echo "__OF_BOOT_DMESG_BEGIN__"
cat /tmp/of_boot_dmesg.txt
echo "__OF_RUNTIME_DMESG_BEGIN__"
cat /tmp/of_runtime_dmesg.txt
echo "__OF_JSON_BEGIN__"
cat /tmp/of_probe.json
"""

    res = run_qemu.run_guest_command(
        kernel=kernel,
        dtb_path=patched_dtb,
        cmd=guest_cmd,
        verbose=verbose,
    )
    assert res.returncode == 0, f"OF probe guest command failed:\n{res.stdout}"

    boot_part, rest = res.stdout.split("__OF_BOOT_DMESG_BEGIN__\n", 1)[1].split(
        "\n__OF_RUNTIME_DMESG_BEGIN__\n", 1
    )
    runtime_part, json_part = rest.split("\n__OF_JSON_BEGIN__\n", 1)

    audit_dmesg_text(boot_part, DMESG_BOOT_FATAL_RE, f"OF boot ({kernel})")
    audit_dmesg_text(runtime_part, DMESG_RUNTIME_SPLAT_RE, f"OF runtime ({kernel})")

    data = json.loads(json_part)
    assert data["config"]["rate_hz"] == 125
    assert data["config"]["accel_range_g"] == 8
    assert data["config"]["gyro_range_dps"] == 1000
    assert data["config"]["profile"] == "const_accel"
    assert data["config"]["noise_level"] == 3
    assert data["samples_processed"] == 40
    assert data["faults"]["seq_gap_events"] == 0
    assert data["attitude"]["pitch_deg"] < -8.0
