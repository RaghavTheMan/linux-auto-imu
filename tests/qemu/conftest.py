#!/usr/bin/env python3
"""Shared pytest fixtures and dmesg audit helpers for QEMU E2E tests."""

from __future__ import annotations

import json
import pathlib
import re
import sys
from typing import Any

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import run_qemu  # noqa: E402


DMESG_BOOT_FATAL_RE = re.compile(
    r"(?:BUG:|WARNING:|BUG:\s*KASAN|INFO:\s*possible|"
    r"possible deadlock|inconsistent lock state|"
    r"sleeping function called from invalid context|"
    r"refcount_t:|Call trace:|Unable to handle kernel|"
    r"Internal error:|Kernel panic|general protection fault|UBSAN:)",
    re.IGNORECASE,
)

DMESG_RUNTIME_SPLAT_RE = re.compile(
    r"(?:BUG:|WARNING:|KASAN|lockdep|possible.*locking|"
    r"possible deadlock|inconsistent lock state|"
    r"sleeping function called from invalid context|"
    r"refcount_t:|Call trace:|Unable to handle kernel|"
    r"Internal error:|Kernel panic|general protection fault|UBSAN:)",
    re.IGNORECASE,
)


def audit_dmesg_text(
    text: str, pattern: re.Pattern[str], label: str
) -> None:
    """Assert that kernel dmesg lines contain zero matching splats."""
    hits = [line for line in text.splitlines() if pattern.search(line)]
    if hits:
        joined = "\n".join(hits)
        raise AssertionError(
            f"Kernel dmesg splats detected during {label}:\n{joined}"
        )


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--kernel",
        action="store",
        choices=("perf", "debug"),
        default="debug",
        help="QEMU kernel flavor to test (perf or debug; default: debug)",
    )
    parser.addoption(
        "--qemu-verbose",
        action="store_true",
        default=False,
        help="Stream QEMU guest serial console output to stderr",
    )


class QemuTestGuest:
    """High-level helper wrapping a persistent QEMU session for E2E tests."""

    def __init__(self, session: run_qemu.QemuSession, kernel: str) -> None:
        self.session = session
        self.kernel = kernel

    def run(
        self,
        cmd: str,
        *,
        timeout: float | None = None,
        check: bool = True,
    ) -> run_qemu.QemuRunResult:
        res = self.session.run(cmd, timeout=timeout)
        if check and res.returncode != 0:
            raise AssertionError(
                f"Guest command failed (rc={res.returncode}):\n"
                f"CMD:\n{cmd}\nSTDOUT:\n{res.stdout}"
            )
        return res

    def read_sysfs(self, path: str) -> str:
        return self.run(f"cat {path}").stdout.strip()

    def run_json(
        self,
        cmd: str,
        json_path: str,
        *,
        timeout: float | None = None,
    ) -> dict[str, Any]:
        self.run(cmd, timeout=timeout, check=True)
        raw = self.run(f"cat {json_path}").stdout
        return json.loads(raw)

    def clear_dmesg(self) -> None:
        self.run("dmesg -c >/dev/null")

    def audit_dmesg(self, label: str = "runtime") -> str:
        out = self.run("dmesg -c").stdout
        audit_dmesg_text(out, DMESG_RUNTIME_SPLAT_RE, label)
        return out

    def ensure_unloaded(self) -> None:
        self.run("if lsmod | grep -q '^auto_imu '; then rmmod auto_imu; fi")


@pytest.fixture(scope="session")
def qemu_guest(request: pytest.FixtureRequest) -> QemuTestGuest:
    kernel: str = request.config.getoption("--kernel")
    verbose: bool = request.config.getoption("--qemu-verbose")

    with run_qemu.QemuSession(kernel=kernel, verbose=verbose) as session:
        guest = QemuTestGuest(session, kernel)
        boot_dmesg = guest.run("dmesg -c").stdout
        audit_dmesg_text(boot_dmesg, DMESG_BOOT_FATAL_RE, f"boot ({kernel})")
        yield guest
        try:
            guest.ensure_unloaded()
        finally:
            guest.audit_dmesg(f"session_teardown ({kernel})")


@pytest.fixture()
def clean_module(qemu_guest: QemuTestGuest) -> QemuTestGuest:
    qemu_guest.ensure_unloaded()
    qemu_guest.clear_dmesg()
    yield qemu_guest
    try:
        qemu_guest.ensure_unloaded()
    finally:
        qemu_guest.audit_dmesg("test_teardown")
