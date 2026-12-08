"""Read-only preflight checks: services, versions, and commits; never the arm."""

from __future__ import annotations

import argparse
import json
import socket
import sys
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from .neodroid import readiness_probe
from .versions import version_report

DEFAULT_TIMEOUT_S = 2.0


@dataclass(frozen=True)
class Check:
    """One named preflight result."""

    name: str
    ok: bool
    detail: str


@dataclass(frozen=True)
class Report:
    """The preflight outcome."""

    checks: Tuple[Check, ...]

    @property
    def ok(self) -> bool:
        return all(check.ok for check in self.checks)


Probe = Callable[[], Check]


def tcp_check(name: str, host: str, port: int, timeout: float = DEFAULT_TIMEOUT_S) -> Check:
    """Check that a TCP port accepts a connection."""
    try:
        connection = socket.create_connection((host, port), timeout=timeout)
    except OSError as exc:
        return Check(name, False, f"{host}:{port} unreachable: {exc}")
    connection.close()
    return Check(name, True, f"{host}:{port} reachable")


def bridge_check(base_url: str, timeout: float = DEFAULT_TIMEOUT_S) -> Check:
    """Check the camera bridge's ``/health`` endpoint."""
    url = base_url.rstrip("/") + "/health"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except Exception as exc:
        return Check("camera-bridge", False, f"{url} failed: {exc}")
    if not payload.get("ok"):
        return Check("camera-bridge", False, f"{url} reported {payload}")
    return Check("camera-bridge", True, f"{url} cameras={payload.get('cameras')}")


def artoo_check(host: str, port: int, ready_timeout: float = 30.0) -> Check:
    """Handshake with the station and wait for the M4 lifecycle to be warm."""
    ok, detail = readiness_probe(host, port, ready_timeout)
    return Check("artoo", ok, detail)


def openpi_check(host: str, port: int, timeout: float = DEFAULT_TIMEOUT_S) -> Check:
    """Read the openpi server's connect metadata without running inference."""
    try:
        from openpi_client import msgpack_numpy
        from websockets.sync.client import connect

        with connect(f"ws://{host}:{port}", open_timeout=timeout, close_timeout=timeout) as websocket:
            metadata = msgpack_numpy.unpackb(websocket.recv(timeout=timeout))
    except Exception as exc:
        return Check("openpi", False, f"{host}:{port} metadata failed: {exc}")
    keys = ",".join(sorted(str(key) for key in metadata)) if isinstance(metadata, dict) else type(metadata).__name__
    return Check("openpi", True, f"{host}:{port} metadata keys={keys}")


def run_checks(checks: Sequence[Tuple[str, Probe]]) -> Report:
    """Run each probe, converting an unexpected exception into a failed check."""
    results: List[Check] = []
    for name, probe in checks:
        try:
            results.append(probe())
        except Exception as exc:
            results.append(Check(name, False, f"probe raised {type(exc).__name__}: {exc}"))
    return Report(tuple(results))


def build_checks(args: argparse.Namespace) -> List[Tuple[str, Probe]]:
    """The read-only check set for one stack."""
    checks: List[Tuple[str, Probe]] = [
        ("openpi", lambda: openpi_check(args.policy_host, args.policy_port, args.timeout)),
    ]
    if args.stack == "official":
        checks.append(("droid-nuc", lambda: tcp_check("droid-nuc", args.nuc_host, args.nuc_port, args.timeout)))
        checks.append(("camera-bridge", lambda: bridge_check(args.bridge_url, args.timeout)))
    else:
        checks.append(("artoo", lambda: artoo_check(args.robot_host, args.robot_port, args.ready_timeout)))
    return checks


def render(report: Report, versions: Dict[str, str]) -> str:
    """Format the report and provenance for a terminal."""
    lines = [f"{'ok  ' if check.ok else 'FAIL'} {check.name}: {check.detail}" for check in report.checks]
    lines.append("versions: " + json.dumps(versions, sort_keys=True))
    lines.append("PREFLIGHT OK" if report.ok else "PREFLIGHT FAILED")
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the read-only checks and print the report."""
    args = _parse_args(argv)
    report = run_checks(build_checks(args))
    print(render(report, version_report(Path(__file__).resolve().parents[2])), flush=True)
    return 0 if report.ok else 1


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="read-only m3_policy preflight")
    parser.add_argument("--stack", choices=("official", "neodroid"), required=True)
    parser.add_argument("--policy-host", default="127.0.0.1")
    parser.add_argument("--policy-port", type=int, default=8000)
    parser.add_argument("--robot-host", default="10.42.0.1")
    parser.add_argument("--robot-port", type=int, default=9090)
    parser.add_argument("--nuc-host", default="10.42.0.1")
    parser.add_argument("--nuc-port", type=int, default=4242)
    parser.add_argument("--bridge-url", default="http://10.42.0.1:8765")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    parser.add_argument("--ready-timeout", type=float, default=30.0, help="neodroid lifecycle readiness wait")
    return parser.parse_args(argv)


if __name__ == "__main__":
    sys.exit(main())
