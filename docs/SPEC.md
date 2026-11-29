# SPEC.md — `linux-auto-imu` Technical Specification & Decision Log

## 1. Overview & Positioning
- **Problem:** Demonstrating deterministic Linux kernel sensor driver engineering and low-latency C++17 userspace fusion pipelines without proprietary automotive boards requires a reproducible, end-to-end virtualized Linux kernel and userspace verification environment.
- **Solution:** An out-of-tree Linux 6.12 LTS character/platform device driver (`auto_imu.ko`) emulating a 6-axis automotive IMU via `hrtimer` callbacks, paired with a zero-external-dependency C++17 `epoll` sensor-fusion daemon (`auto_imu_daemon`), verified inside a dual-kernel (`perf` + `debug`) ARM64 QEMU `virt` Buildroot 2025.02 LTS sandbox.
- **Honest Framing:**
  - `auto_imu.ko` is a virtualized `hrtimer`-backed QEMU ARM64 prototype. Measured latency histograms reflect QEMU TCG emulated timing and Linux scheduler behavior, **not** physical SPI/I2C hardware IRQ latency on real silicon.
  - For physical IMU sensors in production Linux BSPs (6-axis MEMS IMUs in `drivers/iio/imu/`), the upstream **Linux Industrial I/O (IIO)** subsystem (`iio_simple_dummy`, `iio-trig-hrtimer`) is the production standard. Building this character/platform driver from first principles deliberately surfaces and tests the underlying kernel primitives (`cdev`, `kfifo`, `hrtimer`, `spin_lock_irqsave`, `mutex`, `wait_queue`, `.poll`, `ioctl`, `sysfs`, and `device`/`cdev` hot-unplug lifetime).

## 2. Scope Boundaries
- **In Scope:**
  - Shared Linux UAPI header (`include/uapi/auto_imu.h`) using `<linux/types.h>` (`__u64`, `__s16`, `__u32`) with compile-time `sizeof == 32` and `offsetof` assertions in C and C++17.
  - Dual-mode `platform_driver` (`of_match_table`, `device_property_read_u32()`, `create_virtual_dev=1` fallback with `PROPERTY_ENTRY_U32`, DT binding docs + `.dtsi`, runtime `sysfs` `bind`/`unbind`).
  - `evdev`-style per-`open()` fan-out `kfifo` ring buffers (cap 16 clients, explicit drop-newest policy, per-client `ioctl` + aggregate `sysfs` overrun counters).
  - Pure-integer Q15 sine LUT + `xorshift32` in-kernel 6-axis waveform & fault synthesizer (`idle`, `const_accel`, `cornering`, `vibration`, `hard_brake`; faults: saturation, stuck-sensor, high-G impact).
  - Zero-dependency C++17 `libauto_imu_core` + `auto_imu_daemon` (pre-allocated hot-loop `epoll` batch ingestion, `ComplementaryFilter` + 2-axis `KalmanAttitudeFilter`, deterministic kinematic fault detector, `CLOCK_MONOTONIC` IRQ-to-userspace latency histograms, optional `SCHED_FIFO` + `mlockall`) + `auto_imu_stress`.
  - Dual-kernel (`-autoimu-perf` and `-autoimu-debug`), single-rootfs Buildroot 2025.02 LTS ARM64 sandbox with ABI-matched `/lib/modules/$(uname -r)/extra/auto_imu.ko`.
  - Automated host ASan/UBSan tests, QEMU `debug` E2E/concurrency/`unbind`-while-open/20x `modprobe`-`rmmod` suite, and QEMU `perf` latency/jitter/`ftrace` benchmark reports.
- **Out of Scope:**
  - INT8 / ML neural classifiers (dropped to maximize Embedded Linux / BSP engineering focus).
  - Physical SPI/I2C bus bring-up or proprietary vehicle telemetry logs.
  - Hard real-time `PREEMPT_RT` SLA claims under QEMU TCG.

## 3. UAPI Contract (`include/uapi/auto_imu.h`)
- **`struct auto_imu_sample` (32 bytes, naturally aligned, zero padding):**
  - `__u64 timestamp_ns` (offset `0`): `ktime_get_ns()` monotonic kernel timestamp.
  - `__u64 seq` (offset `8`): monotonic 64-bit sample sequence counter starting at `1`.
  - `__s16 accel[3]` (offset `16`): raw 16-bit signed ADC counts (`X, Y, Z`), clipped at `[-32767, +32767]`.
  - `__s16 gyro[3]` (offset `22`): raw 16-bit signed ADC counts (`X, Y, Z`), clipped at `[-32767, +32767]`.
  - `__u32 flags` (offset `28`): portable shift/mask bitfield encoding active `accel_range_idx` (`[1:0]`), `gyro_range_idx` (`[3:2]`), `profile_id` (`[7:4]`), and hardware/fault flags (`[11:8]`).
- **`read()` Framing:** Multi-sample batch `read()` returning up to `count / 32` complete samples per syscall (`-EINVAL` if `count < 32`). Blocking by default; returns `-EAGAIN` under `O_NONBLOCK` when FIFO is empty; returns `-ENODEV` on device unbind/removal.
- **`ioctl` Magic (`0xA1`):** `GET_CONFIG`, `SET_CONFIG`, `GET_CLIENT_STATS`, `FLUSH`, `INJECT_FAULT`, `RESET_STATS`.

## 4. Architecture Decision Log (ADRs)
- **ADR-001 (Pure Embedded Linux Positioning):** Drop optional INT8 ML classifier; invest complexity into `platform_driver`, `sysfs` `ATTRIBUTE_GROUPS`, disconnect-safe lifetime, `lockdep`/KASAN testing, and `SCHED_FIFO` latency analysis.
- **ADR-002 (`evdev`-Style Per-`open()` Fan-Out + Drop-Newest):** Each `open()` owns an independent `kfifo` (cap 16 clients) via `filp->private_data` with drop-newest on full FIFO, keeping `hrtimer` producer locking minimal and isolating slow consumers from fast readers.
- **ADR-003 (Dual-Mode `platform_driver` with `PROPERTY_ENTRY_U32`):** Support `of_match_table` (`autoimu,virtual-imu-v1`) + `device_property_read_u32()`, and register a default virtual `platform_device` (`create_virtual_dev=1`) carrying `PROPERTY_ENTRY_U32` properties via `platform_device_register_full()` so firmware-property parsing runs on stock QEMU `virt` boots without brittle DTB patching.
- **ADR-004 (Dual-Kernel / Single-Rootfs Verification):** Build `-autoimu-perf` (`CONFIG_PREEMPT=y`, `CONFIG_FTRACE=y`) and `-autoimu-debug` (`CONFIG_PROVE_LOCKING=y`, `CONFIG_KASAN_OUTLINE=y`, `CONFIG_DEBUG_ATOMIC_SLEEP=y`, `CONFIG_DEBUG_SPINLOCK=y`, `CONFIG_DEBUG_MUTEXES=y`) sharing one rootfs, installing ABI-matched `auto_imu.ko` under `/lib/modules/$(uname -r)/extra/` with `depmod`.
- **ADR-005 (Hardware-Realistic 32B Raw ADC UAPI):** Use `<linux/types.h>` (`__u64`, `__s16`, `__u32`) with self-describing range bits in `flags` so mid-stream `ioctl` range changes never mis-scale already-buffered samples.
- **ADR-006 (Embedded `struct device` + `cdev_device_add()`/`del()` Lifetime):** Embed `struct device` inside `struct auto_imu_dev` initialized via `device_initialize()` and published via `cdev_device_add()` / `cdev_device_del()` (rather than `devm_kzalloc` + standalone `cdev_add`) so `cdev->kobj.parent` pins `auto_imu_dev` through VFS core across concurrent `open()` vs. `sysfs unbind`/`remove()` races, eliminating any window where `kref` drops before `open()` acquires it.
- **ADR-007 (`hrtimer_forward_now()` Anti-Storm Guard):** Use `hrtimer_forward_now()` in the `hrtimer` callback and check `idev->removed || !idev->streaming` under `clients_lock` before returning `HRTIMER_RESTART` vs. `HRTIMER_NORESTART`, preventing catch-up timer storms during QEMU TCG host scheduling pauses.
- **ADR-008 (Zero-Dep C++17 Daemon & Zero Hot-Loop Allocations):** Use C++17 STL + Linux/POSIX syscalls only; pre-allocate batch read buffers and latency histogram buckets before entering `epoll_wait`; provide both `ComplementaryFilter` and 2-axis `KalmanAttitudeFilter` plus `--rt-prio` (`SCHED_FIFO` + `mlockall`).

## 5. Risk Register
| ID | Risk | Severity | Mitigation |
|---|---|---|---|
| **R-1** | `CONFIG_KASAN` + `CONFIG_PROVE_LOCKING` slows QEMU TCG boot/runtime | Medium | Use `CONFIG_KASAN_OUTLINE=y`, `-m 1024M -smp 2`, run debug tests at 50-200 Hz, isolate 1000 Hz benchmarks to `-autoimu-perf`. |
| **R-2** | Lock ordering inversion across `ioctl`/`sysfs`/`hrtimer`/`read` | High | Enforce strict 4-level hierarchy (`read_mutex -> cfg_mutex -> clients_lock -> fifo_lock`), bounce buffer for `copy_to_user`, validate on `-autoimu-debug`. |
| **R-3** | UAF on `sysfs unbind` while client holds open `/dev/auto_imu` | High | Embedded `struct device` + `cdev_device_add()`/`del()` + `device.release` free path; dedicated KASAN E2E test in the QEMU E2E suite. |
| **R-4** | CRLF or space-in-path breaks Kbuild / Buildroot / shell scripts | Medium | Enforce LF in `.gitattributes` + `scripts/check_hygiene.sh`; build strictly in space-free Linux `ext4` `$AUTO_IMU_BUILD_DIR`. |
| **R-5** | QEMU TCG timing jitter makes wall-clock tests flaky | Medium | Assert deterministic counts/sequences/invariants in E2E tests and report honest TCG latency distributions in benchmarks. |
