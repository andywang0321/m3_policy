"""Tests for the read-only preflight checks."""

import argparse
import json
import socket
import threading
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer

from m3_policy.preflight import (
    Check,
    Report,
    artoo_check,
    bridge_check,
    build_checks,
    openpi_check,
    render,
    run_checks,
    tcp_check,
)


class _HealthHandler(BaseHTTPRequestHandler):
    def do_GET(self):  # noqa: N802 (http.server API)
        body = json.dumps({"ok": True, "cameras": ["wrist", "exterior"]}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format, *args):
        return


class TestChecks(unittest.TestCase):
    def test_run_checks_collects_results_and_exceptions(self) -> None:
        report = run_checks(
            [
                ("ok", lambda: Check("ok", True, "fine")),
                ("bad", lambda: Check("bad", False, "no")),
                ("boom", lambda: (_ for _ in ()).throw(RuntimeError("x"))),
            ]
        )
        self.assertFalse(report.ok)
        self.assertEqual([check.ok for check in report.checks], [True, False, False])
        self.assertIn("RuntimeError", report.checks[2].detail)

    def test_tcp_check_against_a_listening_socket(self) -> None:
        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        host, port = server.getsockname()
        try:
            self.assertTrue(tcp_check("local", host, port).ok)
        finally:
            server.close()
        self.assertFalse(tcp_check("closed", host, port).ok)

    def test_bridge_check_against_a_local_health_server(self) -> None:
        server = HTTPServer(("127.0.0.1", 0), _HealthHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        host, port = server.server_address
        try:
            check = bridge_check(f"http://{host}:{port}")
        finally:
            server.shutdown()
            server.server_close()
        self.assertTrue(check.ok)
        self.assertIn("wrist", check.detail)

    def test_bridge_check_reports_a_closed_port(self) -> None:
        self.assertFalse(bridge_check("http://127.0.0.1:1").ok)

    def test_openpi_check_reports_a_closed_port(self) -> None:
        self.assertFalse(openpi_check("127.0.0.1", 1, timeout=0.2).ok)

    def test_artoo_check_reports_a_closed_port(self) -> None:
        self.assertFalse(artoo_check("127.0.0.1", 1, ready_timeout=0.2).ok)


class TestReport(unittest.TestCase):
    def test_render(self) -> None:
        report = Report((Check("a", True, "ok"), Check("b", False, "bad")))
        text = render(report, {"git": "abc"})
        self.assertIn("ok   a", text)
        self.assertIn("FAIL b", text)
        self.assertIn("PREFLIGHT FAILED", text)
        self.assertIn("abc", text)

    def test_build_checks_selects_the_stack_services(self) -> None:
        official = build_checks(_args("official"))
        neodroid = build_checks(_args("neodroid"))
        self.assertEqual([name for name, _ in official], ["openpi", "droid-nuc", "camera-bridge"])
        self.assertEqual([name for name, _ in neodroid], ["openpi", "artoo"])


def _args(stack: str) -> argparse.Namespace:
    return argparse.Namespace(
        stack=stack,
        policy_host="127.0.0.1",
        policy_port=8000,
        robot_host="10.42.0.1",
        robot_port=9090,
        nuc_host="10.42.0.1",
        nuc_port=4242,
        bridge_url="http://10.42.0.1:8765",
        timeout=0.2,
        ready_timeout=0.2,
    )


if __name__ == "__main__":
    unittest.main()
