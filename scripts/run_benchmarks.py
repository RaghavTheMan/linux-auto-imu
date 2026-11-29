#!/usr/bin/env python3
"""Execute the -autoimu-perf benchmark matrix and emit JSON/Markdown/ftrace reports."""

from __future__ import annotations

import argparse
import datetime
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
from typing import Any

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import run_qemu  # noqa: E402

SYSFS_CLASS_DIR = "/sys/class/auto_imu/auto_imu"
DMESG_FATAL_RE = re.compile(
    r"(Kernel panic|BUG:|WARNING:|Oops:|Call trace:|lockdep|KASAN)",
    re.IGNORECASE,
)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run linux-auto-imu -autoimu-perf benchmarks in ARM64 QEMU."
    )
    parser.add_argument(
        "--build-dir",
        type=pathlib.Path,
        default=run_qemu.default_build_dir(),
        help="Space-free Buildroot build directory (default: $AUTO_IMU_BUILD_DIR or ~/.cache/linux-auto-imu-build)",
    )
    parser.add_argument(
        "--out-dir",
        type=pathlib.Path,
        default=REPO_ROOT / "benchmarks" / "results",
        help="Output directory for JSON, Markdown, and ftrace reports",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=4.0,
        help="Duration in seconds for rate sweep and scheduling runs (default: 4.0)",
    )
    parser.add_argument(
        "--overrun-duration",
        type=float,
        default=3.5,
        help="Duration in seconds per slow-consumer overrun sweep point (default: 3.5)",
    )
    parser.add_argument(
        "--load-workers",
        type=int,
        default=4,
        help="Number of CPU-burn workers for SCHED_OTHER vs SCHED_FIFO test (default: 4)",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Stream QEMU serial output to stderr",
    )
    return parser.parse_args(argv)


def _must_run(session: run_qemu.QemuSession, cmd: str, *, timeout: float = 120.0) -> str:
    res = session.run(cmd, timeout=timeout)
    if res.returncode != 0:
        raise RuntimeError(
            f"Guest command failed (rc={res.returncode}): {cmd}\n"
            f"Output:\n{res.stdout}"
        )
    return res.stdout


def _extract_lat_summary(raw: dict[str, Any]) -> dict[str, Any]:
    return {
        "count": int(raw["count"]),
        "negative_clamped": int(raw["negative_clamped"]),
        "min_us": float(raw["min_us"]),
        "mean_us": float(raw["mean_us"]),
        "p50_us": float(raw["p50_us"]),
        "p95_us": float(raw["p95_us"]),
        "p99_us": float(raw["p99_us"]),
        "p999_us": float(raw["p999_us"]),
        "max_us": float(raw["max_us"]),
    }


def _extract_period_summary(raw: dict[str, Any]) -> dict[str, Any]:
    return {
        "count": int(raw["count"]),
        "min_us": float(raw["min_us"]),
        "mean_us": float(raw["mean_us"]),
        "p50_us": float(raw["p50_us"]),
        "p95_us": float(raw["p95_us"]),
        "p99_us": float(raw["p99_us"]),
        "max_us": float(raw["max_us"]),
    }


def run_rate_sweep(session: run_qemu.QemuSession, duration: float) -> list[dict[str, Any]]:
    results: list[dict[str, Any]] = []
    for rate in (100, 500, 1000):
        out_path = f"/tmp/bench_rate_{rate}.json"
        cmd = (
            f"auto_imu_daemon --filter=kalman --profile=cornering "
            f"--rate={rate} --duration={duration:.2f} "
            f"--json-out={out_path} --quiet && cat {out_path}"
        )
        raw = json.loads(_must_run(session, cmd, timeout=max(60.0, duration * 10.0)))

        if int(raw["samples_processed"]) <= 0:
            raise RuntimeError(f"Rate {rate} Hz produced zero samples")
        if int(raw["faults"]["seq_gap_events"]) != 0:
            raise RuntimeError(f"Rate {rate} Hz had unexpected seq_gap_events={raw['faults']['seq_gap_events']}")
        if int(raw["client_stats"]["overruns"]) != 0:
            raise RuntimeError(f"Rate {rate} Hz had unexpected overruns={raw['client_stats']['overruns']}")
        if not raw["attitude"]["kalman_positive_definite"]:
            raise RuntimeError(f"Rate {rate} Hz lost Kalman covariance positive-definiteness")

        results.append(
            {
                "configured_rate_hz": int(raw["config"]["rate_hz"]),
                "measured_rate_hz": float(raw["measured_rate_hz"]),
                "samples_processed": int(raw["samples_processed"]),
                "batches_read": int(raw["batches_read"]),
                "elapsed_sec": float(raw["elapsed_sec"]),
                "latency_us": _extract_lat_summary(raw["latency_us"]),
                "sample_period_us": _extract_period_summary(raw["sample_period_us"]),
                "overruns": int(raw["client_stats"]["overruns"]),
                "seq_gap_events": int(raw["faults"]["seq_gap_events"]),
            }
        )
    return results


def _run_loaded_daemon(
    session: run_qemu.QemuSession,
    *,
    duration: float,
    load_workers: int,
    rt_args: str,
    out_path: str,
) -> dict[str, Any]:
    cmd = (
        "set -e\n"
        "pids=''\n"
        "i=0\n"
        f"while [ \"$i\" -lt {load_workers} ]; do\n"
        "  awk 'BEGIN { a=1; while(1) { a=(a*1664525+1013904223)%4294967296 } }' >/dev/null 2>&1 &\n"
        "  pids=\"$pids $!\"\n"
        "  i=$((i + 1))\n"
        "done\n"
        "trap 'kill $pids 2>/dev/null || true; wait $pids 2>/dev/null || true' EXIT\n"
        f"auto_imu_daemon --filter=kalman --profile=cornering --rate=500 --duration={duration:.2f} "
        f"{rt_args} --json-out={out_path} --quiet\n"
        "kill $pids 2>/dev/null || true\n"
        "wait $pids 2>/dev/null || true\n"
        "trap - EXIT\n"
        f"cat {out_path}\n"
    )
    return json.loads(_must_run(session, cmd, timeout=max(90.0, duration * 15.0)))


def run_sched_comparison(
    session: run_qemu.QemuSession,
    *,
    duration: float,
    load_workers: int,
) -> dict[str, Any]:
    raw_other = _run_loaded_daemon(
        session,
        duration=duration,
        load_workers=load_workers,
        rt_args="",
        out_path="/tmp/bench_sched_other.json",
    )
    raw_fifo = _run_loaded_daemon(
        session,
        duration=duration,
        load_workers=load_workers,
        rt_args="--rt-prio=80 --mlock",
        out_path="/tmp/bench_sched_fifo.json",
    )

    rt = raw_fifo["rt"]
    if not rt["sched_fifo"] or int(rt["priority"]) != 80 or not rt["mlock"]:
        raise RuntimeError(f"SCHED_FIFO + mlockall not active in report: {rt}")

    def _summarize(raw: dict[str, Any], label: str) -> dict[str, Any]:
        return {
            "policy": label,
            "sched_fifo": bool(raw["rt"]["sched_fifo"]),
            "rt_priority": int(raw["rt"]["priority"]),
            "mlock": bool(raw["rt"]["mlock"]),
            "configured_rate_hz": int(raw["config"]["rate_hz"]),
            "measured_rate_hz": float(raw["measured_rate_hz"]),
            "samples_processed": int(raw["samples_processed"]),
            "elapsed_sec": float(raw["elapsed_sec"]),
            "latency_us": _extract_lat_summary(raw["latency_us"]),
            "overruns": int(raw["client_stats"]["overruns"]),
            "seq_gap_events": int(raw["faults"]["seq_gap_events"]),
        }

    return {
        "rate_hz": 500,
        "load_workers": load_workers,
        "sched_other": _summarize(raw_other, "SCHED_OTHER"),
        "sched_fifo": _summarize(raw_fifo, "SCHED_FIFO (prio=80, mlockall)"),
    }


def run_overrun_sweep(
    session: run_qemu.QemuSession,
    overrun_duration: float,
) -> list[dict[str, Any]]:
    sweep: list[dict[str, Any]] = []
    for sleep_ms in (10, 50, 100, 250, 500):
        out_path = f"/tmp/bench_overrun_{sleep_ms}.json"
        cmd = (
            "set -e\n"
            f"before=$(cat {SYSFS_CLASS_DIR}/total_overruns)\n"
            f"auto_imu_stress --mode=slow-consumer --rate=500 --duration={overrun_duration:.2f} "
            f"--fast-readers=1 --slow-batch=16 --sleep-ms={sleep_ms} --json-out={out_path}\n"
            f"after=$(cat {SYSFS_CLASS_DIR}/total_overruns)\n"
            "printf 'SYSFS_DELTA=%s\\n' \"$((after - before))\"\n"
            f"cat {out_path}\n"
        )
        out = _must_run(session, cmd, timeout=max(90.0, overrun_duration * 15.0))
        first_line, json_body = out.split("\n", 1)
        m = re.match(r"^SYSFS_DELTA=(\d+)$", first_line.strip())
        if not m:
            raise RuntimeError(f"Unexpected sysfs delta output: {first_line!r}")
        sysfs_delta = int(m.group(1))
        raw = json.loads(json_body)

        slow = raw["slow_client"]
        fast = raw["fast_clients"]
        slow_enqueued = int(slow["enqueued"])
        slow_overruns = int(slow["overruns"])
        fast_overruns = int(fast["total_overruns"])
        fast_seq_gaps = int(fast["total_seq_gaps"])

        if fast_overruns != 0 or fast_seq_gaps != 0:
            raise RuntimeError(
                f"Fast reader isolation broken at sleep_ms={sleep_ms}: "
                f"fast_overruns={fast_overruns}, fast_seq_gaps={fast_seq_gaps}"
            )

        denom = slow_enqueued + slow_overruns
        drop_rate_pct = (100.0 * slow_overruns / denom) if denom > 0 else 0.0

        sweep.append(
            {
                "sleep_ms": sleep_ms,
                "slow_batch": int(raw.get("slow_batch", 16)),
                "elapsed_sec": float(raw["elapsed_sec"]),
                "slow_samples_read": int(slow["samples_read"]),
                "slow_enqueued": slow_enqueued,
                "slow_overruns": slow_overruns,
                "drop_rate_pct": round(drop_rate_pct, 3),
                "sysfs_overrun_delta": sysfs_delta,
                "fast_samples_read": int(fast["total_samples"]),
                "fast_overruns": fast_overruns,
                "fast_seq_gaps": fast_seq_gaps,
            }
        )

    max_sleep_pt = sweep[-1]
    if max_sleep_pt["slow_overruns"] <= 0:
        raise RuntimeError(
            f"Expected slow_overruns > 0 at sleep_ms={max_sleep_pt['sleep_ms']}, got {max_sleep_pt['slow_overruns']}"
        )
    return sweep


def _extract_ftrace_snippet(lines: list[str]) -> list[str]:
    headers: list[str] = []
    events: list[str] = []
    for line in lines:
        if line.startswith("#"):
            headers.append(line)
        elif line.strip():
            events.append(line)

    # Prefer a window anchored around the first auto_imu_timer_cb that also shows read/poll if nearby.
    anchor = 0
    for idx, ev in enumerate(events):
        if "auto_imu_read" in ev:
            anchor = max(0, idx - 8)
            break
    if anchor == 0:
        for idx, ev in enumerate(events):
            if "auto_imu_timer_cb" in ev:
                anchor = idx
                break

    selected_events = events[anchor : anchor + 15]
    return headers[:4] + selected_events


def capture_ftrace(session: run_qemu.QemuSession) -> tuple[list[str], list[str]]:
    cmd = (
        "set -e\n"
        "T=/sys/kernel/tracing\n"
        "if ! grep -q \" $T \" /proc/mounts; then\n"
        "  mkdir -p \"$T\"\n"
        "  mount -t tracefs none \"$T\"\n"
        "fi\n"
        "echo 0 > \"$T/tracing_on\"\n"
        "echo nop > \"$T/current_tracer\"\n"
        ": > \"$T/trace\"\n"
        "if ! echo 'auto_imu_*' > \"$T/set_ftrace_filter\" 2>/dev/null; then\n"
        "  echo ':mod:auto_imu' > \"$T/set_ftrace_filter\"\n"
        "fi\n"
        "echo function > \"$T/current_tracer\"\n"
        "echo 1 > \"$T/tracing_on\"\n"
        "auto_imu_daemon --filter=kalman --rate=200 --max-samples=25 --quiet\n"
        "echo 0 > \"$T/tracing_on\"\n"
        "head -n 200 \"$T/trace\" > /tmp/ftrace_auto_imu.txt\n"
        "echo nop > \"$T/current_tracer\"\n"
        ": > \"$T/set_ftrace_filter\"\n"
        "cat /tmp/ftrace_auto_imu.txt\n"
    )
    raw_text = _must_run(session, cmd, timeout=90.0)
    if "auto_imu_timer_cb" not in raw_text or "auto_imu_read" not in raw_text:
        raise RuntimeError(
            "Captured ftrace output is missing required auto_imu_timer_cb or auto_imu_read entries.\n"
            f"Trace head:\n{raw_text[:1000]}"
        )
    raw_lines = raw_text.splitlines()[:200]
    snippet = _extract_ftrace_snippet(raw_lines)
    return raw_lines, snippet


def _run_size_tool(size_bin: str, artifact: pathlib.Path) -> dict[str, int] | None:
    try:
        proc = subprocess.run(
            [size_bin, str(artifact)],
            capture_output=True,
            text=True,
            check=True,
            timeout=15.0,
        )
    except (OSError, subprocess.CalledProcessError):
        return None
    lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip()]
    if len(lines) < 2:
        return None
    parts = lines[1].split()
    if len(parts) < 4:
        return None
    return {
        "text_bytes": int(parts[0]),
        "data_bytes": int(parts[1]),
        "bss_bytes": int(parts[2]),
        "dec_bytes": int(parts[3]),
    }


def collect_binary_footprints(build_dir: pathlib.Path) -> dict[str, Any]:
    target_dir = build_dir / "br-out" / "target"
    images_dir = build_dir / "br-out" / "images"
    host_size = build_dir / "br-out" / "host" / "bin" / "aarch64-linux-size"
    size_bin = str(host_size) if host_size.is_file() else (shutil.which("size") or "size")

    binary_specs = [
        ("auto_imu.ko (perf)", "/lib/modules/6.12.27-autoimu-perf/extra/auto_imu.ko"),
        ("auto_imu.ko (debug)", "/lib/modules/6.12.27-autoimu-debug/extra/auto_imu.ko"),
        ("auto_imu_daemon", "/usr/bin/auto_imu_daemon"),
        ("auto_imu_stress", "/usr/bin/auto_imu_stress"),
    ]
    binaries: list[dict[str, Any]] = []
    for name, rel_path in binary_specs:
        full_path = target_dir / rel_path.lstrip("/")
        if not full_path.is_file():
            raise FileNotFoundError(f"Expected target artifact missing: {rel_path}")
        entry: dict[str, Any] = {
            "name": name,
            "target_path": rel_path,
            "file_bytes": full_path.stat().st_size,
        }
        sections = _run_size_tool(size_bin, full_path)
        if sections is not None:
            entry.update(sections)
        binaries.append(entry)

    images: list[dict[str, Any]] = []
    for img_name in ("Image-perf", "Image-debug", "rootfs.ext4"):
        img_path = images_dir / img_name
        if not img_path.exists():
            raise FileNotFoundError(f"Expected Buildroot image missing: {img_name}")
        real_bytes = img_path.resolve().stat().st_size
        images.append(
            {
                "name": img_name,
                "file_bytes": real_bytes,
                "file_mib": round(real_bytes / (1024.0 * 1024.0), 2),
            }
        )

    return {"binaries": binaries, "images": images}


def render_markdown(report: dict[str, Any]) -> str:
    env = report["environment"]
    lines: list[str] = [
        "# linux-auto-imu Benchmark Report (`-autoimu-perf`)",
        "",
        f"- **Generated (UTC):** `{report['generated_utc']}`",
        f"- **Guest Kernel:** `{env['kernel_release']}` (`{env['machine']}`)",
        f"- **QEMU Machine:** `{env['qemu_machine']}` (`{env['vcpus']} vCPUs`, `{env['memory']}` RAM)",
        "",
        "> [!NOTE]",
        "> All measurements were captured inside ARM64 QEMU `virt` TCG emulation. Latency numbers reflect QEMU TCG timer/scheduler behavior and Linux kernel/userspace overhead, not bare-metal SPI/I2C hardware IRQ timing.",
        "",
        "## 1. Unloaded Sampling Rate Sweep (Kalman Filter, Cornering Profile)",
        "",
        "| Target Rate (Hz) | Measured Rate (Hz) | Samples | Batches | Mean Latency (us) | p50 (us) | p95 (us) | p99 (us) | p99.9 (us) | Max (us) | Overruns | Seq Gaps |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in report["rate_sweep"]:
        lat = r["latency_us"]
        lines.append(
            f"| {r['configured_rate_hz']} | {r['measured_rate_hz']:.2f} | "
            f"{r['samples_processed']} | {r['batches_read']} | "
            f"{lat['mean_us']:.1f} | {lat['p50_us']:.1f} | {lat['p95_us']:.1f} | "
            f"{lat['p99_us']:.1f} | {lat['p999_us']:.1f} | {lat['max_us']:.1f} | "
            f"{r['overruns']} | {r['seq_gap_events']} |"
        )

    lines.extend(
        [
            "",
            "### Sample Period Stability (`sample_period_us`)",
            "",
            "| Target Rate (Hz) | Nominal Period (us) | Mean Period (us) | p50 (us) | p95 (us) | p99 (us) | Max (us) |",
            "|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for r in report["rate_sweep"]:
        per = r["sample_period_us"]
        nom = 1_000_000.0 / r["configured_rate_hz"]
        lines.append(
            f"| {r['configured_rate_hz']} | {nom:.1f} | {per['mean_us']:.1f} | "
            f"{per['p50_us']:.1f} | {per['p95_us']:.1f} | {per['p99_us']:.1f} | {per['max_us']:.1f} |"
        )

    sc = report["sched_comparison"]
    lines.extend(
        [
            "",
            f"## 2. `SCHED_OTHER` vs. `SCHED_FIFO` + `mlockall` Under CPU Load ({sc['rate_hz']} Hz, {sc['load_workers']} CPU Workers)",
            "",
            "| Policy | Measured Rate (Hz) | Samples | Mean Latency (us) | p50 (us) | p95 (us) | p99 (us) | p99.9 (us) | Max (us) | Overruns | Seq Gaps |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for item in (sc["sched_other"], sc["sched_fifo"]):
        lat = item["latency_us"]
        lines.append(
            f"| {item['policy']} | {item['measured_rate_hz']:.2f} | {item['samples_processed']} | "
            f"{lat['mean_us']:.1f} | {lat['p50_us']:.1f} | {lat['p95_us']:.1f} | "
            f"{lat['p99_us']:.1f} | {lat['p999_us']:.1f} | {lat['max_us']:.1f} | "
            f"{item['overruns']} | {item['seq_gap_events']} |"
        )

    lines.extend(
        [
            "",
            "## 3. Slow-Consumer Overrun Curve & Fast-Reader Isolation (500 Hz, `batch=16`, FIFO Cap 512)",
            "",
            "| Slow Sleep (ms) | Slow Read | Slow Enqueued | Slow Overruns | Drop Rate (%) | Sysfs Delta | Fast Read | Fast Overruns | Fast Seq Gaps |",
            "|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for pt in report["overrun_curve"]:
        lines.append(
            f"| {pt['sleep_ms']} | {pt['slow_samples_read']} | {pt['slow_enqueued']} | "
            f"{pt['slow_overruns']} | {pt['drop_rate_pct']:.2f}% | {pt['sysfs_overrun_delta']} | "
            f"{pt['fast_samples_read']} | {pt['fast_overruns']} | {pt['fast_seq_gaps']} |"
        )

    lines.extend(
        [
            "",
            "## 4. Kernel `ftrace` Capture (`auto_imu_*`, 200 Hz)",
            "",
            "```text",
            *report["ftrace_snippet"],
            "```",
            "",
            "Full raw capture (up to 200 lines): [ftrace_auto_imu.txt](ftrace_auto_imu.txt)",
            "",
            "## 5. Binary & Image Footprint",
            "",
            "| Artifact | Target Path | File Size (B) | `.text` (B) | `.data` (B) | `.bss` (B) |",
            "|---|---|---:|---:|---:|---:|",
        ]
    )
    for b in report["footprints"]["binaries"]:
        lines.append(
            f"| `{b['name']}` | `{b['target_path']}` | {b['file_bytes']} | "
            f"{b.get('text_bytes', '-')} | {b.get('data_bytes', '-')} | {b.get('bss_bytes', '-')} |"
        )

    lines.extend(
        [
            "",
            "| Image | Size (B) | Size (MiB) |",
            "|---|---:|---:|",
        ]
    )
    for img in report["footprints"]["images"]:
        lines.append(f"| `{img['name']}` | {img['file_bytes']} | {img['file_mib']:.2f} |")

    lines.append("")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    build_dir = args.build_dir
    out_dir = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    footprints = collect_binary_footprints(build_dir)

    with run_qemu.QemuSession(
        kernel="perf",
        build_dir=build_dir,
        memory="1024M",
        smp=2,
        verbose=args.verbose,
    ) as session:
        env_out = _must_run(
            session,
            "set -e\n"
            "uname -r\n"
            "uname -m\n"
            "grep -c '^processor' /proc/cpuinfo\n"
            "dmesg -c >/dev/null\n"
            "modprobe auto_imu\n",
        )
        env_lines = [ln.strip() for ln in env_out.splitlines() if ln.strip()]
        kernel_release, machine, vcpus_str = env_lines[0], env_lines[1], env_lines[2]
        if not kernel_release.endswith("-autoimu-perf"):
            raise RuntimeError(f"Expected -autoimu-perf kernel, got {kernel_release!r}")

        rate_sweep = run_rate_sweep(session, args.duration)
        sched_comparison = run_sched_comparison(
            session,
            duration=args.duration,
            load_workers=args.load_workers,
        )
        overrun_curve = run_overrun_sweep(session, args.overrun_duration)
        ftrace_lines, ftrace_snippet = capture_ftrace(session)

        dmesg_tail = _must_run(session, "rmmod auto_imu && dmesg")
        bad_lines = [ln for ln in dmesg_tail.splitlines() if DMESG_FATAL_RE.search(ln)]
        if bad_lines:
            raise RuntimeError("Unexpected kernel diagnostic in perf dmesg:\n" + "\n".join(bad_lines))

    report: dict[str, Any] = {
        "generated_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "environment": {
            "kernel_release": kernel_release,
            "machine": machine,
            "qemu_machine": "virt (cortex-a57, TCG)",
            "vcpus": int(vcpus_str),
            "memory": "1024M",
        },
        "rate_sweep": rate_sweep,
        "sched_comparison": sched_comparison,
        "overrun_curve": overrun_curve,
        "ftrace_snippet": ftrace_snippet,
        "footprints": footprints,
    }

    ftrace_path = out_dir / "ftrace_auto_imu.txt"
    json_path = out_dir / "benchmark_report.json"
    md_path = out_dir / "benchmark_report.md"

    ftrace_path.write_text("\n".join(ftrace_lines) + "\n", encoding="utf-8", newline="\n")
    json_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n")
    md_path.write_text(render_markdown(report), encoding="utf-8", newline="\n")

    print(f"Wrote {json_path.relative_to(REPO_ROOT)}")
    print(f"Wrote {md_path.relative_to(REPO_ROOT)}")
    print(f"Wrote {ftrace_path.relative_to(REPO_ROOT)}")
    print("BENCHMARKS_OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
