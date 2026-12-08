"""Offline tests for the DROID camera-wrapper mount (no pyzed, no DROID)."""

import importlib.util
import io
import os
import threading
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "droid_remote" / "multi_camera_wrapper.py"


def _load_wrapper_module():
    spec = importlib.util.spec_from_file_location("m3b_multi_camera_wrapper", MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class _FrameHandler(BaseHTTPRequestHandler):
    body = b""

    def do_GET(self):  # noqa: N802 (http.server API)
        self.send_response(200)
        self.send_header("Content-Length", str(len(self.body)))
        self.end_headers()
        self.wfile.write(self.body)

    def log_message(self, format, *args):
        return


def _npz_body(wrist: np.ndarray, exterior: np.ndarray) -> bytes:
    buffer = io.BytesIO()
    np.savez(buffer, wrist=wrist, exterior=exterior)
    return buffer.getvalue()


class TestMultiCameraWrapper(unittest.TestCase):
    def test_read_cameras_returns_bgr_images(self) -> None:
        module = _load_wrapper_module()
        wrist = np.zeros((180, 320, 3), dtype=np.uint8)
        wrist[..., 0] = 7
        exterior = np.zeros((180, 320, 3), dtype=np.uint8)
        exterior[..., 1] = 9
        _FrameHandler.body = _npz_body(wrist, exterior)
        server = HTTPServer(("127.0.0.1", 0), _FrameHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        host, port = server.server_address
        previous = os.environ.get("DROID_CAMERA_BRIDGE_URL")
        os.environ["DROID_CAMERA_BRIDGE_URL"] = f"http://{host}:{port}/frame"
        try:
            wrapper = module.MultiCameraWrapper({})
            images, timestamps = wrapper.read_cameras()
        finally:
            server.shutdown()
            server.server_close()
            if previous is None:
                os.environ.pop("DROID_CAMERA_BRIDGE_URL", None)
            else:
                os.environ["DROID_CAMERA_BRIDGE_URL"] = previous
        self.assertEqual(set(images["image"]), {"wrist_left", "exterior_left"})
        self.assertEqual(images["image"]["wrist_left"].shape, (180, 320, 3))
        self.assertEqual(images["image"]["wrist_left"][0, 0, 0], 7)
        self.assertEqual(timestamps, {})

    def test_rejects_a_wrong_shape(self) -> None:
        module = _load_wrapper_module()
        wrist = np.zeros((10, 10, 3), dtype=np.uint8)
        exterior = np.zeros((180, 320, 3), dtype=np.uint8)
        _FrameHandler.body = _npz_body(wrist, exterior)
        server = HTTPServer(("127.0.0.1", 0), _FrameHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        host, port = server.server_address
        previous = os.environ.get("DROID_CAMERA_BRIDGE_URL")
        os.environ["DROID_CAMERA_BRIDGE_URL"] = f"http://{host}:{port}/frame"
        try:
            with self.assertRaises(RuntimeError):
                module.MultiCameraWrapper({}).read_cameras()
        finally:
            server.shutdown()
            server.server_close()
            if previous is None:
                os.environ.pop("DROID_CAMERA_BRIDGE_URL", None)
            else:
                os.environ["DROID_CAMERA_BRIDGE_URL"] = previous


if __name__ == "__main__":
    unittest.main()
