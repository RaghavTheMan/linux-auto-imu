# linux-auto-imu Benchmark Report (`-autoimu-perf`)

- **Generated (UTC):** `2026-11-29T09:49:56Z`
- **Guest Kernel:** `6.12.27-autoimu-perf` (`aarch64`)
- **QEMU Machine:** `virt (cortex-a57, TCG)` (`2 vCPUs`, `1024M` RAM)

> [!NOTE]
> All measurements were captured inside ARM64 QEMU `virt` TCG emulation. Latency numbers reflect QEMU TCG timer/scheduler behavior and Linux kernel/userspace overhead, not bare-metal SPI/I2C hardware IRQ timing.

## 1. Unloaded Sampling Rate Sweep (Kalman Filter, Cornering Profile)

| Target Rate (Hz) | Measured Rate (Hz) | Samples | Batches | Mean Latency (us) | p50 (us) | p95 (us) | p99 (us) | p99.9 (us) | Max (us) | Overruns | Seq Gaps |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 100 | 99.98 | 400 | 400 | 115.5 | 110.0 | 130.0 | 220.0 | 2840.3 | 2840.3 | 0 | 0 |
| 500 | 499.93 | 2000 | 2000 | 78.1 | 80.0 | 110.0 | 150.0 | 240.0 | 288.8 | 0 | 0 |
| 1000 | 1000.14 | 4001 | 4001 | 69.8 | 70.0 | 100.0 | 120.0 | 270.0 | 447.7 | 0 | 0 |

### Sample Period Stability (`sample_period_us`)

| Target Rate (Hz) | Nominal Period (us) | Mean Period (us) | p50 (us) | p95 (us) | p99 (us) | Max (us) |
|---:|---:|---:|---:|---:|---:|---:|
| 100 | 10000.0 | 9999.9 | 10000.0 | 10362.4 | 10362.4 | 10362.4 |
| 500 | 2000.0 | 2000.0 | 2000.0 | 2100.0 | 2300.0 | 2353.3 |
| 1000 | 1000.0 | 1000.0 | 1000.0 | 1050.0 | 1250.0 | 1363.1 |

## 2. `SCHED_OTHER` vs. `SCHED_FIFO` + `mlockall` Under CPU Load (500 Hz, 4 CPU Workers)

| Policy | Measured Rate (Hz) | Samples | Mean Latency (us) | p50 (us) | p95 (us) | p99 (us) | p99.9 (us) | Max (us) | Overruns | Seq Gaps |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SCHED_OTHER | 499.93 | 2000 | 423.8 | 130.0 | 2350.0 | 4350.0 | 4450.0 | 5897.0 | 0 | 0 |
| SCHED_FIFO (prio=80, mlockall) | 501.43 | 2006 | 127.4 | 110.0 | 150.0 | 290.0 | 7000.0 | 10979.0 | 0 | 0 |

## 3. Slow-Consumer Overrun Curve & Fast-Reader Isolation (500 Hz, `batch=16`, FIFO Cap 512)

| Slow Sleep (ms) | Slow Read | Slow Enqueued | Slow Overruns | Drop Rate (%) | Sysfs Delta | Fast Read | Fast Overruns | Fast Seq Gaps |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 10 | 1756 | 1761 | 0 | 0.00% | 0 | 1757 | 0 | 0 |
| 50 | 1104 | 1616 | 142 | 8.08% | 142 | 1757 | 0 | 0 |
| 100 | 560 | 1072 | 732 | 40.58% | 732 | 1756 | 0 | 0 |
| 250 | 224 | 736 | 1141 | 60.79% | 1141 | 1757 | 0 | 0 |
| 500 | 112 | 624 | 1377 | 68.82% | 1377 | 1757 | 0 | 0 |

## 4. Kernel `ftrace` Capture (`auto_imu_*`, 200 Hz)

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

Full raw capture (up to 200 lines): [ftrace_auto_imu.txt](ftrace_auto_imu.txt)

## 5. Binary & Image Footprint

| Artifact | Target Path | File Size (B) | `.text` (B) | `.data` (B) | `.bss` (B) |
|---|---|---:|---:|---:|---:|
| `auto_imu.ko (perf)` | `/lib/modules/6.12.27-autoimu-perf/extra/auto_imu.ko` | 36568 | 12894 | 2124 | 32 |
| `auto_imu.ko (debug)` | `/lib/modules/6.12.27-autoimu-debug/extra/auto_imu.ko` | 65976 | 21005 | 8504 | 576 |
| `auto_imu_daemon` | `/usr/bin/auto_imu_daemon` | 55160 | 48317 | 1304 | 8 |
| `auto_imu_stress` | `/usr/bin/auto_imu_stress` | 71624 | 66319 | 1744 | 16 |

| Image | Size (B) | Size (MiB) |
|---|---:|---:|
| `Image-perf` | 17762816 | 16.94 |
| `Image-debug` | 32991744 | 31.46 |
| `rootfs.ext4` | 134217728 | 128.00 |
