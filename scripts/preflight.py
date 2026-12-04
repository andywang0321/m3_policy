#!/usr/bin/env python3
"""Read-only M3 connectivity check for the bb8 -> chopper topology.

Checks the artoo handshake/spec on bb8 and the openpi policy-server metadata on
chopper. It never calls reset() or step(), so the arm does not move.
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
from typing import Any

DEFAULT_ROBOT_HOST = "127.0.0.1"
DEFAULT_ROBOT_PORT = 50051
DEFAULT_POLICY_HOST = "10.42.0.2"
DEFAULT_POLICY_PORT = 8000
DEFAULT_TIMEOUT_S = 3.0


def _tcp_ok(host: str, port: int, timeout_s: float) -> str | None:
    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            return None
    except OSError as exc:
        return f"{host}:{port}: {type(exc).__name__}: {exc}"


def _robot_check(host: str, port: int, timeout_s: float) -> dict[str, Any]:
    from threepio import Robot

    try:
        with Robot(host=host, port=port, timeout=timeout_s) as robot:
            spec = robot.spec()
            return {
                "ok": True,
                "host": host,
                "port": port,
                "control_rate_hz": robot.control_rate,
                "achieved_rate_hz": spec.get("achieved_rate_hz"),
                "manifest": robot.manifest.station,
            }
    except Exception as exc:  # connection failures are the expected case here
        return {"ok": False, "host": host, "port": port, "error": f"{type(exc).__name__}: {exc}"}


def _policy_check(host: str, port: int, timeout_s: float) -> dict[str, Any]:
    problem = _tcp_ok(host, port, timeout_s)
    if problem is not None:
        return {"ok": False, "host": host, "port": port, "error": problem}
    try:
        from openpi_client.websocket_client_policy import WebsocketClientPolicy

        client = WebsocketClientPolicy(host, port)
        metadata = client.get_server_metadata()
        return {"ok": True, "host": host, "port": port, "metadata": metadata}
    except Exception as exc:
        return {"ok": False, "host": host, "port": port, "error": f"{type(exc).__name__}: {exc}"}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read-only M3 connectivity preflight")
    parser.add_argument("--robot-host", default=DEFAULT_ROBOT_HOST)
    parser.add_argument("--robot-port", type=int, default=DEFAULT_ROBOT_PORT)
    parser.add_argument("--policy-host", default=DEFAULT_POLICY_HOST)
    parser.add_argument("--policy-port", type=int, default=DEFAULT_POLICY_PORT)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    args = parser.parse_args(argv)
    result = {
        "robot": _robot_check(args.robot_host, args.robot_port, args.timeout),
        "policy": _policy_check(args.policy_host, args.policy_port, args.timeout),
    }
    print(json.dumps(result, indent=2, default=str, sort_keys=True))
    return 0 if result["robot"]["ok"] and result["policy"]["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
