#!/usr/bin/env python3
"""QEMU ARM64 virt runner for linux-auto-imu (-autoimu-perf and -autoimu-debug)."""

from __future__ import annotations

import argparse
import base64
import dataclasses
import errno
import os
import pathlib
import pty
import re
import select
import shutil
import signal
import subprocess
import sys
import termios
import time
import uuid


@dataclasses.dataclass
class QemuRunResult:
    """Result returned by run_guest_command."""

    returncode: int
    stdout: str
    serial_log: str
    elapsed_sec: float


def default_build_dir() -> pathlib.Path:
    env_dir = os.environ.get("AUTO_IMU_BUILD_DIR")
    if env_dir:
        return pathlib.Path(env_dir)
    return pathlib.Path.home() / ".cache" / "linux-auto-imu-build"


def default_share_dir(build_dir: pathlib.Path) -> pathlib.Path:
    env_dir = os.environ.get("AUTO_IMU_SHARE_DIR")
    if env_dir:
        return pathlib.Path(env_dir)
    return build_dir / "qemu-share"


def build_qemu_cmd(
    *,
    kernel_path: pathlib.Path,
    rootfs_path: pathlib.Path,
    share_dir: pathlib.Path,
    memory: str,
    smp: int,
    snapshot: bool,
    dtb_path: pathlib.Path | None = None,
    append_extra: str = "",
) -> list[str]:
    if not kernel_path.is_file():
        raise FileNotFoundError(f"Kernel image not found: {kernel_path}")
    if not rootfs_path.is_file():
        raise FileNotFoundError(f"Rootfs image not found: {rootfs_path}")
    if dtb_path is not None and not dtb_path.is_file():
        raise FileNotFoundError(f"DTB file not found: {dtb_path}")

    share_dir.mkdir(parents=True, exist_ok=True)

    drive_opt = f"file={rootfs_path},if=none,format=raw,id=hd0"
    if snapshot:
        drive_opt += ",snapshot=on"

    append_parts = [
        "root=/dev/vda",
        "rw",
        "console=ttyAMA0,115200",
        "rootwait",
    ]
    if append_extra.strip():
        append_parts.append(append_extra.strip())

    cmd = [
        "qemu-system-aarch64",
        "-machine",
        "virt",
        "-cpu",
        "cortex-a57",
        "-smp",
        str(smp),
        "-m",
        str(memory),
        "-nographic",
        "-no-reboot",
        "-nic",
        "none",
        "-kernel",
        str(kernel_path),
    ]
    if dtb_path is not None:
        cmd.extend(["-dtb", str(dtb_path)])

    cmd.extend(
        [
            "-drive",
            drive_opt,
            "-device",
            "virtio-blk-device,drive=hd0",
            "-fsdev",
            f"local,security_model=none,id=fsdev0,path={share_dir}",
            "-device",
            "virtio-9p-device,id=fs0,fsdev=fsdev0,mount_tag=hostshare",
            "-append",
            " ".join(append_parts),
        ]
    )
    return cmd


def _configure_raw_pty(fd: int) -> None:
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(termios.ICRNL | termios.INLCR | termios.IGNCR | termios.IXON)
    attrs[1] &= ~(termios.OPOST | termios.ONLCR)
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    attrs[6][termios.VMIN] = 1
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def _read_until(
    *,
    master_fd: int,
    proc: subprocess.Popen[bytes],
    buf: list[str],
    pattern: re.Pattern[str],
    timeout_sec: float,
    verbose: bool,
) -> re.Match[str]:
    deadline = time.monotonic() + timeout_sec
    while True:
        joined = "".join(buf).replace("\r\n", "\n")
        if "Kernel panic - not syncing" in joined:
            # Drain briefly so panic backtrace is captured in logs
            _drain_pty(master_fd, buf, duration_sec=0.5, verbose=verbose)
            tail = "".join(buf).replace("\r\n", "\n")[-4000:]
            raise RuntimeError(f"Guest kernel panic detected:\n{tail}")

        match = pattern.search(joined)
        if match is not None:
            return match

        if proc.poll() is not None:
            _drain_pty(master_fd, buf, duration_sec=0.1, verbose=verbose)
            tail = "".join(buf).replace("\r\n", "\n")[-4000:]
            raise RuntimeError(
                f"QEMU exited prematurely (rc={proc.returncode}) while waiting for "
                f"{pattern.pattern!r}:\n{tail}"
            )

        remaining = deadline - time.monotonic()
        if remaining <= 0:
            tail = joined[-4000:]
            raise TimeoutError(
                f"Timed out after {timeout_sec:.1f}s waiting for {pattern.pattern!r}.\n"
                f"Serial tail:\n{tail}"
            )

        rlist, _, _ = select.select([master_fd], [], [], min(0.2, remaining))
        if not rlist:
            continue
        try:
            chunk = os.read(master_fd, 4096)
        except OSError as exc:
            if exc.errno in (errno.EIO, errno.EBADF):
                continue
            raise
        if not chunk:
            continue
        text = chunk.decode("utf-8", errors="replace")
        buf.append(text)
        if verbose:
            sys.stderr.write(text)
            sys.stderr.flush()


def _drain_pty(
    master_fd: int,
    buf: list[str],
    *,
    duration_sec: float,
    verbose: bool,
) -> None:
    end = time.monotonic() + duration_sec
    while time.monotonic() < end:
        rlist, _, _ = select.select([master_fd], [], [], max(0.01, end - time.monotonic()))
        if not rlist:
            break
        try:
            chunk = os.read(master_fd, 4096)
        except OSError:
            break
        if not chunk:
            break
        text = chunk.decode("utf-8", errors="replace")
        buf.append(text)
        if verbose:
            sys.stderr.write(text)
            sys.stderr.flush()


def _write_all(fd: int, data: bytes) -> None:
    view = memoryview(data)
    written = 0
    while written < len(view):
        n = os.write(fd, view[written:])
        if n <= 0:
            raise OSError("Short write to QEMU PTY")
        written += n


def dump_virt_dtb(
    *,
    out_dtb: pathlib.Path,
    rootfs_path: pathlib.Path,
    share_dir: pathlib.Path,
    memory: str = "1024M",
    smp: int = 2,
) -> pathlib.Path:
    """Dump the QEMU virt machine DTB using matching machine and virtio options."""
    if shutil.which("qemu-system-aarch64") is None:
        raise FileNotFoundError("qemu-system-aarch64 not found in PATH")
    if not rootfs_path.is_file():
        raise FileNotFoundError(f"Rootfs image not found: {rootfs_path}")

    out_dtb.parent.mkdir(parents=True, exist_ok=True)
    share_dir.mkdir(parents=True, exist_ok=True)

    cmd = [
        "qemu-system-aarch64",
        "-machine",
        f"virt,dumpdtb={out_dtb}",
        "-cpu",
        "cortex-a57",
        "-smp",
        str(smp),
        "-m",
        str(memory),
        "-nographic",
        "-nic",
        "none",
        "-drive",
        f"file={rootfs_path},if=none,format=raw,id=hd0,snapshot=on",
        "-device",
        "virtio-blk-device,drive=hd0",
        "-fsdev",
        f"local,security_model=none,id=fsdev0,path={share_dir}",
        "-device",
        "virtio-9p-device,id=fs0,fsdev=fsdev0,mount_tag=hostshare",
    ]
    subprocess.run(cmd, capture_output=True, text=True, check=True, timeout=30.0)
    if not out_dtb.is_file():
        raise FileNotFoundError(f"QEMU did not write DTB to {out_dtb}")
    return out_dtb


class QemuSession:
    """Persistent ARM64 QEMU virt serial session supporting multiple framed commands."""

    def __init__(
        self,
        *,
        kernel: str,
        build_dir: pathlib.Path | None = None,
        share_dir: pathlib.Path | None = None,
        memory: str = "1024M",
        smp: int = 2,
        boot_timeout: float | None = None,
        cmd_timeout: float | None = None,
        snapshot: bool = True,
        dtb_path: pathlib.Path | None = None,
        append_extra: str = "",
        verbose: bool = False,
    ) -> None:
        self.kernel = kernel
        self.build_dir = build_dir or default_build_dir()
        self.share_dir = share_dir or default_share_dir(self.build_dir)
        self.memory = memory
        self.smp = smp
        self.boot_timeout = (
            boot_timeout if boot_timeout is not None else (180.0 if kernel == "debug" else 90.0)
        )
        self.cmd_timeout = (
            cmd_timeout if cmd_timeout is not None else (240.0 if kernel == "debug" else 120.0)
        )
        self.snapshot = snapshot
        self.dtb_path = dtb_path
        self.append_extra = append_extra
        self.verbose = verbose

        self._master_fd: int = -1
        self._slave_fd: int = -1
        self._proc: subprocess.Popen[bytes] | None = None
        self._serial_chunks: list[str] = []

    @property
    def serial_log(self) -> str:
        return "".join(self._serial_chunks).replace("\r\n", "\n")

    def start(self) -> QemuSession:
        if self._proc is not None:
            raise RuntimeError("QemuSession already started")
        if shutil.which("qemu-system-aarch64") is None:
            raise FileNotFoundError("qemu-system-aarch64 not found in PATH")

        kernel_path = self.build_dir / "br-out" / "images" / f"Image-{self.kernel}"
        rootfs_path = self.build_dir / "br-out" / "images" / "rootfs.ext4"

        qemu_cmd = build_qemu_cmd(
            kernel_path=kernel_path,
            rootfs_path=rootfs_path,
            share_dir=self.share_dir,
            memory=self.memory,
            smp=self.smp,
            snapshot=self.snapshot,
            dtb_path=self.dtb_path,
            append_extra=self.append_extra,
        )

        self._master_fd, self._slave_fd = pty.openpty()
        _configure_raw_pty(self._slave_fd)
        self._serial_chunks = []

        try:
            self._proc = subprocess.Popen(
                qemu_cmd,
                stdin=self._slave_fd,
                stdout=self._slave_fd,
                stderr=self._slave_fd,
                close_fds=True,
                start_new_session=True,
            )
            os.close(self._slave_fd)
            self._slave_fd = -1

            # 1. Wait for Buildroot login prompt
            _read_until(
                master_fd=self._master_fd,
                proc=self._proc,
                buf=self._serial_chunks,
                pattern=re.compile(r"auto-imu login:\s*$", re.MULTILINE),
                timeout_sec=self.boot_timeout,
                verbose=self.verbose,
            )

            # 2. Log in as root and wait for initial shell prompt
            _write_all(self._master_fd, b"root\n")
            _read_until(
                master_fd=self._master_fd,
                proc=self._proc,
                buf=self._serial_chunks,
                pattern=re.compile(r"(?:^|\n)#\s*$"),
                timeout_sec=30.0,
                verbose=self.verbose,
            )

            # 3. Disable PTY echo, silence console printk noise (ring buffer intact), sync prompt
            tok = uuid.uuid4().hex[:12]
            sync_cmd = (
                f"stty -echo; dmesg -n 1; export PS1=''; "
                f"printf '\\n__AUTOIMU_SYNC_{tok}__\\n'\n"
            )
            _write_all(self._master_fd, sync_cmd.encode("utf-8"))
            _read_until(
                master_fd=self._master_fd,
                proc=self._proc,
                buf=self._serial_chunks,
                pattern=re.compile(rf"(?:^|\n)__AUTOIMU_SYNC_{tok}__(?:\n|$)"),
                timeout_sec=15.0,
                verbose=self.verbose,
            )
            return self
        except Exception:
            self.close()
            raise

    def run(self, cmd: str, *, timeout: float | None = None) -> QemuRunResult:
        if self._proc is None or self._master_fd < 0:
            raise RuntimeError("QemuSession is not active")
        if self._proc.poll() is not None:
            raise RuntimeError(f"QEMU process already exited (rc={self._proc.returncode})")

        effective_timeout = timeout if timeout is not None else self.cmd_timeout
        tok = uuid.uuid4().hex[:12]
        cmd_buf: list[str] = []
        temp_script_path: pathlib.Path | None = None
        t0 = time.monotonic()

        try:
            b64 = base64.b64encode(cmd.encode("utf-8")).decode("ascii")
            if len(b64) <= 1200:
                run_line = (
                    f"printf '\\n__AUTOIMU_BEGIN_{tok}__\\n'; "
                    f"printf '%s' '{b64}' | base64 -d | sh; "
                    f"_rc=$?; "
                    f"printf '\\n__AUTOIMU_END_{tok}:%d__\\n' \"$_rc\"\n"
                )
            else:
                temp_name = f".autoimu_cmd_{tok}.sh"
                temp_script_path = self.share_dir / temp_name
                temp_script_path.write_text(cmd + "\n", encoding="utf-8", newline="\n")
                run_line = (
                    f"printf '\\n__AUTOIMU_BEGIN_{tok}__\\n'; "
                    f"sh '/mnt/host/{temp_name}'; "
                    f"_rc=$?; "
                    f"printf '\\n__AUTOIMU_END_{tok}:%d__\\n' \"$_rc\"\n"
                )

            _write_all(self._master_fd, run_line.encode("utf-8"))
            end_re = re.compile(
                rf"__AUTOIMU_BEGIN_{tok}__\n(.*?)\n__AUTOIMU_END_{tok}:(\d+)__",
                re.DOTALL,
            )
            match = _read_until(
                master_fd=self._master_fd,
                proc=self._proc,
                buf=cmd_buf,
                pattern=end_re,
                timeout_sec=effective_timeout,
                verbose=self.verbose,
            )
            guest_stdout = match.group(1)
            guest_rc = int(match.group(2))
            return QemuRunResult(
                returncode=guest_rc,
                stdout=guest_stdout,
                serial_log=(self.serial_log + "".join(cmd_buf).replace("\r\n", "\n")),
                elapsed_sec=time.monotonic() - t0,
            )
        finally:
            if cmd_buf:
                self._serial_chunks.extend(cmd_buf)
            if temp_script_path is not None:
                try:
                    temp_script_path.unlink(missing_ok=True)
                except OSError:
                    pass

    def close(self) -> None:
        try:
            if self._proc is not None and self._proc.poll() is None and self._master_fd >= 0:
                try:
                    _write_all(self._master_fd, b"poweroff -f\n")
                    self._proc.wait(timeout=5.0)
                except (OSError, subprocess.TimeoutExpired):
                    pass
        finally:
            if self._slave_fd >= 0:
                try:
                    os.close(self._slave_fd)
                except OSError:
                    pass
                self._slave_fd = -1
            if self._master_fd >= 0:
                try:
                    os.close(self._master_fd)
                except OSError:
                    pass
                self._master_fd = -1
            if self._proc is not None and self._proc.poll() is None:
                try:
                    os.killpg(self._proc.pid, signal.SIGKILL)
                except OSError:
                    try:
                        self._proc.kill()
                    except OSError:
                        pass
                try:
                    self._proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    pass
            self._proc = None

    def __enter__(self) -> QemuSession:
        return self.start()

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.close()


def run_guest_command(
    *,
    kernel: str,
    cmd: str,
    build_dir: pathlib.Path | None = None,
    share_dir: pathlib.Path | None = None,
    memory: str = "1024M",
    smp: int = 2,
    boot_timeout: float | None = None,
    cmd_timeout: float | None = None,
    snapshot: bool = True,
    dtb_path: pathlib.Path | None = None,
    append_extra: str = "",
    verbose: bool = False,
) -> QemuRunResult:
    with QemuSession(
        kernel=kernel,
        build_dir=build_dir,
        share_dir=share_dir,
        memory=memory,
        smp=smp,
        boot_timeout=boot_timeout,
        cmd_timeout=cmd_timeout,
        snapshot=snapshot,
        dtb_path=dtb_path,
        append_extra=append_extra,
        verbose=verbose,
    ) as session:
        return session.run(cmd, timeout=cmd_timeout)


def run_interactive(
    *,
    kernel: str,
    build_dir: pathlib.Path,
    share_dir: pathlib.Path,
    memory: str,
    smp: int,
    snapshot: bool,
    dtb_path: pathlib.Path | None,
    append_extra: str,
) -> int:
    qemu_cmd = build_qemu_cmd(
        kernel_path=build_dir / "br-out" / "images" / f"Image-{kernel}",
        rootfs_path=build_dir / "br-out" / "images" / "rootfs.ext4",
        share_dir=share_dir,
        memory=memory,
        smp=smp,
        snapshot=snapshot,
        dtb_path=dtb_path,
        append_extra=append_extra,
    )
    proc = subprocess.run(qemu_cmd, check=False)
    return proc.returncode


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run linux-auto-imu ARM64 QEMU virt guest (-autoimu-perf or -autoimu-debug)."
    )
    parser.add_argument(
        "--kernel",
        choices=("perf", "debug"),
        default="perf",
        help="Kernel flavor to boot (default: perf)",
    )
    parser.add_argument(
        "--cmd",
        default=None,
        help="Non-interactive shell command to run inside guest; omit for interactive serial console",
    )
    parser.add_argument(
        "--build-dir",
        type=pathlib.Path,
        default=default_build_dir(),
        help="Space-free build directory (default: $AUTO_IMU_BUILD_DIR or ~/.cache/linux-auto-imu-build)",
    )
    parser.add_argument(
        "--share-dir",
        type=pathlib.Path,
        default=None,
        help="Host directory shared via virtio-9p at /mnt/host (default: <build-dir>/qemu-share)",
    )
    parser.add_argument("--memory", default="1024M", help="Guest RAM size (default: 1024M)")
    parser.add_argument("--smp", type=int, default=2, help="Guest vCPU count (default: 2)")
    parser.add_argument(
        "--boot-timeout",
        type=float,
        default=None,
        help="Seconds to wait for login prompt (default: 90 perf / 180 debug)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="Seconds to wait for --cmd completion (default: 120 perf / 240 debug)",
    )
    parser.add_argument(
        "--snapshot",
        dest="snapshot",
        action="store_true",
        help="Mount rootfs.ext4 in QEMU snapshot mode (default)",
    )
    parser.add_argument(
        "--no-snapshot",
        dest="snapshot",
        action="store_false",
        help="Persist guest writes directly to rootfs.ext4",
    )
    parser.set_defaults(snapshot=True)
    parser.add_argument("--dtb", type=pathlib.Path, default=None, help="Optional DTB path")
    parser.add_argument(
        "--append-extra",
        default="",
        help="Extra kernel command line arguments",
    )
    parser.add_argument(
        "--log-file",
        type=pathlib.Path,
        default=None,
        help="Optional path to save full raw serial boot and command log",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Stream full serial console output to stderr",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    share_dir = args.share_dir or default_share_dir(args.build_dir)

    if args.cmd is None:
        return run_interactive(
            kernel=args.kernel,
            build_dir=args.build_dir,
            share_dir=share_dir,
            memory=args.memory,
            smp=args.smp,
            snapshot=args.snapshot,
            dtb_path=args.dtb,
            append_extra=args.append_extra,
        )

    try:
        res = run_guest_command(
            kernel=args.kernel,
            cmd=args.cmd,
            build_dir=args.build_dir,
            share_dir=share_dir,
            memory=args.memory,
            smp=args.smp,
            boot_timeout=args.boot_timeout,
            cmd_timeout=args.cmd_timeout if hasattr(args, "cmd_timeout") else args.timeout,
            snapshot=args.snapshot,
            dtb_path=args.dtb,
            append_extra=args.append_extra,
            verbose=args.verbose,
        )
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    if args.log_file is not None:
        args.log_file.parent.mkdir(parents=True, exist_ok=True)
        args.log_file.write_text(res.serial_log, encoding="utf-8", newline="\n")

    if res.stdout:
        sys.stdout.write(res.stdout)
        if not res.stdout.endswith("\n"):
            sys.stdout.write("\n")
        sys.stdout.flush()

    return res.returncode


if __name__ == "__main__":
    raise SystemExit(main())
