"""Offline tests for the temporary camera bridge HTTP surface (fake ZEDs)."""

import importlib.util
import io
import json
import threading
import unittest
import urllib.error
import urllib.request
from http.server import HTTPServer
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "bb8" / "camera_bridge.py"


def _load_bridge_module():
    spec = importlib.util.spec_from_file_location("m3b_camera_bridge", MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class _Fault:
    def __init__(self, message: str) -> None:
        self.message = message


class _Frame:
    def __init__(self) -> None:
        self.rgb = np.zeros((180, 320, 3), dtype=np.uint8)
        self.rgb[..., 0] = 1


class _Camera:
    def __init__(self, fail: bool = False) -> None:
        self.fail = fail
        self.closed = False

    def read(self):
        if self.fail:
            return _Fault("camera read failed")
        return _Frame()

    def close(self) -> None:
        self.closed = True


class TestCameraBridge(unittest.TestCase):
    def _serve(self):
        module = _load_bridge_module()
        handler = module._make_handler(_Camera(), _Camera(), _Frame, _Fault, 320, 180)
        server = HTTPServer(("127.0.0.1", 0), handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def test_health(self) -> None:
        server = self._serve()
        host, port = server.server_address
        try:
            with urllib.request.urlopen(f"http://{host}:{port}/health", timeout=2.0) as response:
                payload = json.loads(response.read())
        finally:
            server.shutdown()
            server.server_close()
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["cameras"], ["wrist", "exterior"])

    def test_frame_contains_two_bgr_arrays(self) -> None:
        server = self._serve()
        host, port = server.server_address
        try:
            with urllib.request.urlopen(f"http://{host}:{port}/frame", timeout=2.0) as response:
                body = response.read()
        finally:
            server.shutdown()
            server.server_close()
        with np.load(io.BytesIO(body)) as data:
            self.assertEqual(data["wrist"].shape, (180, 320, 3))
            self.assertEqual(data["exterior"].shape, (180, 320, 3))

    def test_unknown_path_is_404(self) -> None:
        server = self._serve()
        host, port = server.server_address
        try:
            with self.assertRaises(urllib.error.HTTPError):
                urllib.request.urlopen(f"http://{host}:{port}/nope", timeout=2.0)
        finally:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
