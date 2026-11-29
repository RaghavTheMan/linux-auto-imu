# linux-auto-imu

Out-of-tree **Linux 6.12 LTS** ARM64 virtual 6-axis automotive IMU kernel driver (`auto_imu.ko`) paired with a zero-external-dependency **C++17** `epoll` sensor-fusion daemon (`auto_imu_daemon`) and stress suite (`auto_imu_stress`), built and verified inside a dual-kernel (`perf` + `debug`) **Buildroot 2025.02 LTS** QEMU `virt` sandbox.

## Key Capabilities

- **Dual-Mode Platform & Character Driver (`driver/auto_imu_main.c`):** Supports Device Tree probing (`of_match_table` = `"autoimu,virtual-imu-v1"`) via `device_property_read_u32()`, plus a default virtual `platform_device` fallback (`create_virtual_dev=1`) carrying `PROPERTY_ENTRY_U32` firmware properties on stock QEMU `virt` boots.
- **Disconnect-Safe Lifetime & Concurrency:** Embedded `struct device` + `cdev_device_add()` / `cdev_device_del()` lifetime, `evdev`-style per-`open()` `kfifo` fan-out (cap 16 clients, 512 samples/client, drop-newest policy), and a strict 4-level lock hierarchy verified under `CONFIG_PROVE_LOCKING` (`lockdep`) and `CONFIG_KASAN_OUTLINE`.
- **Pure-Integer In-Kernel Waveform & Fault Synthesizer (`driver/auto_imu_synth.c`):** Zero floating-point operations in kernel space; Q15 sine LUT + `xorshift32` PRNG generating 5 automotive motion profiles (`idle`, `const_accel`, `cornering`, `vibration`, `hard_brake`) and 3 injectable fault modes (`saturation`, `stuck`, `high_g`).
- **Zero-Allocation Hot-Loop C++17 Daemon (`userspace/`):** Non-blocking `epoll` batch ingestion, 2-axis `KalmanAttitudeFilter` (with gyro bias estimation and covariance positive-definiteness tracking) and `ComplementaryFilter`, deterministic fault detector, pre-allocated log-linear `CLOCK_MONOTONIC` latency histograms, and optional `SCHED_FIFO` + `mlockall`.
- **Dual-Kernel / Single-Rootfs Verification:** One shared Buildroot `rootfs.ext4` with ABI-matched modules under `/lib/modules/$(uname -r)/extra/auto_imu.ko` for `6.12.27-autoimu-perf` (`PREEMPT` + `ftrace`) and `6.12.27-autoimu-debug` (`lockdep` + `KASAN` + `DEBUG_ATOMIC_SLEEP`).

---

## Architecture

```mermaid
flowchart TB
    subgraph Kernel["Linux 6.12.27 ARM64 Kernel Space (auto_imu.ko)"]
        PD["platform_driver (of_match_table / PROPERTY_ENTRY_U32)"]
        HR["hrtimer Callback (auto_imu_timer_cb)"]
        SY["Integer Q15 + xorshift32 Synthesizer (auto_imu_synth.c)"]
        FQ["Per-open() kfifo Fan-Out (max 16 clients, cap 512, drop-newest)"]
        CD["cdev + sysfs (/dev/auto_imu, /sys/class/auto_imu/auto_imu)"]
        PD --> HR
        HR --> SY
        SY --> FQ
        FQ --> CD
    end

    subgraph Userspace["C++17 Userspace (Zero-Dep POSIX / STL)"]
        EP["ImuDevice (epoll + batch read + ioctl)"]
        FF["Attitude Filter (Kalman / Complementary) + FaultDetector"]
        LT["Pre-Allocated LatencyTracker (CLOCK_MONOTONIC)"]
        ST["auto_imu_stress (multi-reader, slow-consumer, ioctl-storm, hold-open)"]
        CD -->|"read(2) 32B samples / ioctl(0xA1)"| EP
        EP --> FF
        FF --> LT
        CD -->|"concurrent stress & unbind tests"| ST
    end
```

---

## UAPI, `ioctl`, and `sysfs` Reference

### 32-Byte `struct auto_imu_sample` ([`include/uapi/auto_imu.h`](include/uapi/auto_imu.h))

All UAPI structs (`auto_imu_sample`, `auto_imu_config`, `auto_imu_client_stats`) are 32 bytes, naturally aligned with zero implicit padding, and verified with compile-time `static_assert` checks under both C11 and C++17 (`scripts/check_uapi_abi.sh`).

| Offset | Size | Field | Type | Description |
|---:|---:|---|---|---|
| `0` | `8` | `timestamp_ns` | `__u64` | `ktime_get_ns()` monotonic kernel timestamp |
| `8` | `8` | `seq` | `__u64` | Monotonic sample sequence counter (starts at `1`) |
| `16` | `6` | `accel[3]` | `__s16[3]` | Raw signed 16-bit ADC counts (`X, Y, Z`), clipped to `[-32767, +32767]` |
| `22` | `6` | `gyro[3]` | `__s16[3]` | Raw signed 16-bit ADC counts (`X, Y, Z`), clipped to `[-32767, +32767]` |
| `28` | `4` | `flags` | `__u32` | `[1:0]` accel range, `[3:2]` gyro range, `[7:4]` profile, `[11:8]` clip/fault flags |

Multi-sample `read(2)` transfers up to `count / 32` samples per call (returning `-EINVAL` if `count < 32`, `-EAGAIN` when empty under `O_NONBLOCK`, and `-ENODEV` after device unbind).

### `ioctl` Commands (Magic `0xA1`)

| Command | Direction / Arg | Purpose |
|---|---|---|
| `AUTO_IMU_IOC_GET_CONFIG` | `_IOR(..., struct auto_imu_config)` | Read active `rate_hz`, ranges, profile, `fault_mask`, and `noise_level` |
| `AUTO_IMU_IOC_SET_CONFIG` | `_IOW(..., struct auto_imu_config)` | Validate and atomically apply sampling rate (`50..1000` Hz) and sensor config |
| `AUTO_IMU_IOC_GET_CLIENT_STATS` | `_IOR(..., struct auto_imu_client_stats)` | Read per-fd `enqueued`, `read_samples`, `overruns`, `fifo_used`, `fifo_cap` |
| `AUTO_IMU_IOC_FLUSH` | `_IO(...)` | Reset the calling client's `kfifo` ring buffer |
| `AUTO_IMU_IOC_INJECT_FAULT` | `_IOW(..., __u32)` | Set or clear active fault bitmask (`saturation`, `stuck`, `high_g`) |
| `AUTO_IMU_IOC_RESET_STATS` | `_IO(...)` | Zero aggregate and per-client sample/overrun counters |

### `sysfs` Attributes (`/sys/class/auto_imu/auto_imu/*`)

| Attribute | Mode | Values / Meaning |
|---|---|---|
| `rate_hz` | `RW` | Sampling frequency (`50`..`1000` Hz) |
| `accel_range` | `RW` | Accelerometer full-scale index (`0`=2g, `1`=4g, `2`=8g, `3`=16g) |
| `gyro_range` | `RW` | Gyroscope full-scale index (`0`=250, `1`=500, `2`=1000, `3`=2000 dps) |
| `profile` | `RW` | `idle`, `const_accel`, `cornering`, `vibration`, `hard_brake` (name or `0`..`4`) |
| `noise_level` | `RW` | Synthetic `xorshift32` noise amplitude (`0`..`100`) |
| `fault_mask` | `RW` | Hex/decimal fault bitmask (`0x0`..`0x7`) |
| `active_clients` | `RO` | Currently open `/dev/auto_imu` file descriptors (`0`..`16`) |
| `streaming` | `RO` | `1` while `hrtimer` acquisition is active, `0` otherwise |
| `total_samples` | `RO` | Total samples produced across the device lifetime |
| `total_overruns` | `RO` | Aggregate drop-newest overrun count across all clients |
| `seq` | `RO` | Latest monotonic sequence number |

---

## Kernel Engineering Highlights

1. **Strict 4-Level Lock Hierarchy (`read_mutex -> cfg_mutex -> clients_lock -> fifo_lock`):**
   - `client->read_mutex` (L1) serializes `read()` and `AUTO_IMU_IOC_FLUSH` per file descriptor.
   - `idev->cfg_mutex` (L2) serializes configuration updates, `open()`/`release()` lifecycle transitions, and `hrtimer_cancel()` / `hrtimer_start()`.
   - `idev->clients_lock` (L3, `spin_lock_irqsave`) protects the client list, `streaming`/`removed` state, and device-wide sequence/telemetry counters.
   - `client->fifo_lock` (L4, leaf `spin_lock_irqsave`) protects each client's `kfifo` and per-client counters.
   - `auto_imu_read()` pops batches into a pre-allocated bounce buffer (`client->bounce_buf`) under `fifo_lock`, drops the spinlock, and calls `copy_to_user()` under `read_mutex` only. `hrtimer_cancel()` is never called while holding any spinlock. Verified cleanly under `CONFIG_PROVE_LOCKING=y` and `CONFIG_DEBUG_ATOMIC_SLEEP=y`.

2. **Disconnect-Safe Lifetime (`cdev_device_add()` / `put_device()` vs. `devm_*` UAF):**
   - `struct auto_imu_dev` embeds `struct device` (`device_initialize()`) and `struct cdev` (`cdev_init()`), registered together with `cdev_device_add()`.
   - Because `cdev_device_add()` links `cdev.kobj.parent` to `&idev->dev.kobj`, VFS `open()` pins the device reference before `auto_imu_open()` runs, and each open client holds an explicit `get_device(&idev->dev)` released in `auto_imu_release()` via `put_device(&idev->dev)`.
   - On `sysfs unbind` or `rmmod`, `auto_imu_remove()` calls `cdev_device_del()`, marks `idev->removed = true`, cancels the `hrtimer`, wakes all blocked readers (`wait_queue_head_t` -> `-ENODEV` / `EPOLLHUP | EPOLLERR`), and drops the driver's own reference with `put_device()`. Memory is freed only in `auto_imu_dev_release()` once the last open fd closes, preventing the classic `devm_kzalloc` use-after-free when a device is unbound while open.

3. **`hrtimer_forward_now()` Anti-Storm Guard:**
   - Inside `auto_imu_timer_cb()`, the driver checks `idev->removed || !idev->streaming` under `clients_lock` and calls `hrtimer_forward_now(timer, period)` rather than `hrtimer_forward()`. If QEMU TCG or the host stalls for tens of milliseconds, advancing relative to `now` avoids bursty catch-up timer storms while maintaining smooth steady-state period tracking.

4. **Drop-Newest vs. Drop-Oldest Fan-Out Trade-Off:**
   - Each `open()` receives an isolated 512-sample `kfifo` (cap 16 concurrent clients). When a slow consumer's ring buffer fills, the hardirq producer increments `client->overruns` and `idev->total_overruns` and drops the incoming sample (**drop-newest**).
   - **Why drop-newest:** The `hrtimer` callback never mutates consumer read indices (`kfifo_out` stays strictly on the consumer side), keeping hardirq critical sections minimal and deterministic while completely isolating fast consumers from slow ones. The trade-off is that once a client saturates, it observes older buffered samples until drained (unless it calls `AUTO_IMU_IOC_FLUSH`), whereas drop-oldest favors freshest state at the cost of producer/consumer head synchronization.

---

## Measured Benchmarks (`-autoimu-perf`) & `ftrace` Evidence

All measurements below were collected by [`scripts/run_benchmarks.py`](scripts/run_benchmarks.py) on `6.12.27-autoimu-perf` (`aarch64`, QEMU `virt` `cortex-a57` TCG, 2 vCPUs, 1024 MiB RAM). Full machine-readable output: [`benchmarks/results/benchmark_report.json`](benchmarks/results/benchmark_report.json) and [`benchmarks/results/benchmark_report.md`](benchmarks/results/benchmark_report.md).

### 1. Unloaded Sampling Rate Sweep (`Kalman`, `cornering` profile)

| Target Rate (Hz) | Measured Rate (Hz) | Samples | Mean Latency (us) | p50 (us) | p95 (us) | p99 (us) | Max (us) | Overruns | Seq Gaps |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 100 | 99.98 | 400 | 115.5 | 110.0 | 130.0 | 220.0 | 2840.3 | 0 | 0 |
| 500 | 499.93 | 2000 | 78.1 | 80.0 | 110.0 | 150.0 | 288.8 | 0 | 0 |
| 1000 | 1000.14 | 4001 | 69.8 | 70.0 | 100.0 | 120.0 | 447.7 | 0 | 0 |

### 2. `SCHED_OTHER` vs. `SCHED_FIFO` + `mlockall` Under CPU Load (500 Hz, 4 CPU Workers)

| Scheduling Policy | Measured Rate (Hz) | Samples | Mean Latency (us) | p50 (us) | p95 (us) | p99 (us) | Max (us) | Overruns | Seq Gaps |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `SCHED_OTHER` | 499.93 | 2000 | 423.8 | 130.0 | 2350.0 | 4350.0 | 5897.0 | 0 | 0 |
| `SCHED_FIFO` (`prio=80`, `mlockall`) | 501.43 | 2006 | 127.4 | 110.0 | 150.0 | 290.0 | 10979.0 | 0 | 0 |

Under 4 competing CPU-bound workers on 2 vCPUs, `SCHED_FIFO` + `mlockall` cut `p99` IRQ-to-userspace wakeup latency from **4350.0 us** down to **290.0 us** (`15x` lower), while an occasional ~11 ms tail outlier reflects host QEMU TCG thread preemption rather than guest kernel scheduling.

### 3. Slow-Consumer Overrun Curve & Fast-Reader Isolation (500 Hz, `batch=16`, FIFO Cap 512)

| Slow Reader Sleep (ms) | Slow Read | Slow Overruns | Drop Rate (%) | `sysfs` `total_overruns` Delta | Concurrent Fast Read | Fast Overruns | Fast Seq Gaps |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 10 | 1756 | 0 | 0.00% | 0 | 1757 | 0 | 0 |
| 50 | 1104 | 142 | 8.08% | 142 | 1757 | 0 | 0 |
| 100 | 560 | 732 | 40.58% | 732 | 1756 | 0 | 0 |
| 250 | 224 | 1141 | 60.79% | 1141 | 1757 | 0 | 0 |
| 500 | 112 | 1377 | 68.82% | 1377 | 1757 | 0 | 0 |

### 4. Captured Kernel `ftrace` Trace (`auto_imu_*`, 200 Hz)

Verbatim excerpt from [`benchmarks/results/ftrace_auto_imu.txt`](benchmarks/results/ftrace_auto_imu.txt) showing hardirq `auto_imu_timer_cb` synthesis (`d.h1.`/`d.h2.`) followed by `epoll` (`auto_imu_poll`) and `auto_imu_read` ~160 us later:

```text
# tracer: function
#
# entries-in-buffer/entries-written: 187/187   #P:2
#
 auto_imu_daemon-200     [001] .....    42.170773: auto_imu_apply_config_locked <-auto_imu_ioctl
 auto_imu_daemon-200     [001] .....    42.170874: auto_imu_ioctl <-__arm64_sys_ioctl
 auto_imu_daemon-200     [001] .....    42.171420: auto_imu_ioctl <-__arm64_sys_ioctl
          <idle>-0       [001] d.h1.    42.175850: auto_imu_timer_cb <-__hrtimer_run_queues
          <idle>-0       [001] d.h2.    42.175877: auto_imu_synth_next <-auto_imu_timer_cb
          <idle>-0       [001] d.h2.    42.175911: auto_imu_sin_q15 <-auto_imu_synth_next
          <idle>-0       [001] d.h2.    42.175917: auto_imu_sin_q15 <-auto_imu_synth_next
 auto_imu_daemon-200     [001] .....    42.176010: auto_imu_poll <-ep_item_poll.isra.0
 auto_imu_daemon-200     [001] .....    42.176144: auto_imu_read <-vfs_read
 auto_imu_daemon-200     [001] .....    42.177218: auto_imu_poll <-ep_item_poll.isra.0
          <idle>-0       [001] d.h1.    42.180843: auto_imu_timer_cb <-__hrtimer_run_queues
          <idle>-0       [001] d.h2.    42.180847: auto_imu_synth_next <-auto_imu_timer_cb
          <idle>-0       [001] d.h2.    42.180849: auto_imu_sin_q15 <-auto_imu_synth_next
          <idle>-0       [001] d.h2.    42.180850: auto_imu_sin_q15 <-auto_imu_synth_next
 auto_imu_daemon-200     [001] .....    42.180926: auto_imu_poll <-ep_item_poll.isra.0
```

### 5. Binary Footprint

| Artifact | Target Path | File Size | `.text` | `.data` | `.bss` |
|---|---|---:|---:|---:|---:|
| `auto_imu.ko` (`perf`) | `/lib/modules/6.12.27-autoimu-perf/extra/auto_imu.ko` | 36,568 B | 12,894 B | 2,124 B | 32 B |
| `auto_imu.ko` (`debug`) | `/lib/modules/6.12.27-autoimu-debug/extra/auto_imu.ko` | 65,976 B | 21,005 B | 8,504 B | 576 B |
| `auto_imu_daemon` | `/usr/bin/auto_imu_daemon` | 55,160 B | 48,317 B | 1,304 B | 8 B |
| `auto_imu_stress` | `/usr/bin/auto_imu_stress` | 71,624 B | 66,319 B | 1,744 B | 16 B |

---

## Honest Framing: QEMU TCG vs. Physical Silicon & Upstream Linux IIO

- **QEMU ARM64 TCG vs. Physical Hardware:** `auto_imu.ko` is a virtualized `hrtimer`-driven prototype running under QEMU Tiny Code Generator (TCG) software binary translation. The latency histograms above measure virtualized kernel/userspace scheduling behavior under TCG host jitter—**not** physical SPI/I2C bus transactions, GPIO DRDY interrupt latency, DMA completion, or hard real-time `PREEMPT_RT` SLAs on bare-metal silicon.
- **Comparison with Upstream Linux IIO (`drivers/iio/imu/`):** In production Linux BSPs, physical 6-axis MEMS IMUs belong in the **Industrial I/O (IIO)** subsystem (using `iio_dev`, `iio_chan_spec`, `iio-trig-hrtimer` or hardware DRDY triggers, `iio_kfifo_buf`, and standard `/sys/bus/iio/devices/iio:deviceX/` ABI). Building `auto_imu.ko` directly on top of `platform_driver`, `cdev`, `kfifo`, `hrtimer`, `wait_queue`, `.poll`, `ioctl`, and `sysfs` `ATTRIBUTE_GROUPS` deliberately exposes and exercises the lower-level kernel concurrency, lifetime, and UAPI mechanisms that IIO abstracts away—making this repository a focused systems engineering proof-of-concept rather than a replacement for upstream IIO drivers. See [`docs/SPEC.md`](docs/SPEC.md) for the full Architecture Decision Log.

---

## Reproducibility & Quickstart

### Prerequisites (Linux / WSL2 Host)

- `qemu-system-aarch64`, `gcc`, `g++`, `cmake`, `make`, `python3`, `pytest`, `rsync`, `curl`, `bc`, `cpio`, `unzip`, `libssl-dev`, `device-tree-compiler` (`dtc`)
- All Kbuild, Buildroot, and CMake builds automatically stage into a space-free Linux `ext4` directory (`$AUTO_IMU_BUILD_DIR`, default `$HOME/.cache/linux-auto-imu-build`), even if the repo sits on a path containing spaces.
- Optional: set `BR2_DL_DIR=/path/to/buildroot-dl` to reuse an existing Buildroot download cache.

### Clone, Build, Verify, and Benchmark

```bash
git clone https://github.com/RaghavTheMan/linux-auto-imu.git ~/linux-auto-imu
cd ~/linux-auto-imu

# 1. Static UAPI ABI (C11 + C++17) & repo hygiene checks
bash scripts/check_uapi_abi.sh
bash scripts/check_hygiene.sh

# 2. Host C++17 unit tests under ASan + UBSan
bash scripts/test_host.sh

# 3. Build shared ARM64 Buildroot rootfs + -autoimu-perf & -autoimu-debug kernels + auto_imu.ko
bash scripts/build_all.sh --rootfs-and-kernels
bash scripts/build_driver.sh

# 4. Run full QEMU E2E, concurrency, overrun, 20x modprobe/rmmod & unbind-while-open suite on debug kernel
pytest -q --tb=short tests/qemu/test_auto_imu_e2e.py --kernel=debug

# 5. Reproduce -autoimu-perf benchmarks and ftrace capture
python3 scripts/run_benchmarks.py

# 6. Optional: boot interactive ARM64 QEMU serial console
python3 scripts/run_qemu.py --kernel=perf
```

---

## Repository Layout

| Path | Contents |
|---|---|
| [`include/uapi/auto_imu.h`](include/uapi/auto_imu.h) | Shared C11 / C++17 32B-aligned UAPI header & `ioctl` ABI |
| [`driver/`](driver/) | Out-of-tree `auto_imu.ko` (`auto_imu_main.c`, `auto_imu_synth.{c,h}`, `Kbuild`, `dts/`) |
| [`userspace/`](userspace/) | Zero-dep C++17 `libauto_imu_core`, `auto_imu_daemon`, `auto_imu_stress`, ASan/UBSan tests |
| [`buildroot-external/`](buildroot-external/) | Buildroot 2025.02 external tree (shared rootfs, `perf` & `debug` kernel fragments) |
| [`tests/qemu/`](tests/qemu/) | Automated `pytest` QEMU E2E, `lockdep`/KASAN, unbind-while-open, and OF probe suite |
| [`scripts/`](scripts/) | Build, ABI/hygiene, QEMU runner, host test, and benchmark orchestration scripts |
| [`benchmarks/results/`](benchmarks/results/) | Checked-in JSON, Markdown, and `ftrace` benchmark reports |
| [`docs/SPEC.md`](docs/SPEC.md) | Technical specification, ADRs, and risk register |
