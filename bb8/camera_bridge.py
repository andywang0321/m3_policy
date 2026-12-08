#!/usr/bin/env python3
"""Temporary read-only ZED camera bridge for the official DROID baseline.

This is baseline-only infrastructure, not a neodroid product component. Stock
DROID expects the ZEDs on the client machine; in this lab they are on ``bb8``
while the DROID client runs on ``chopper``. Copy this file to ``/tmp`` on
``bb8`` and run it with the neodroid venv (which already has PyZED):

    scp bb8/camera_bridge.py bb8:/tmp/m3b_camera_bridge.py
    ssh bb8 '~/neodroid/.venv/bin/python /tmp/m3b_camera_bridge.py \
        --wrist-serial 14452055 --exterior-serial 23474280'

It serves ``/health`` and ``/frame`` (npz with BGR ``wrist``/``exterior``,
180x320 uint8). It never touches the arm and is not imported by m3_policy.
"""

import argparse
import io
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

WIDTH = 320
HEIGHT = 180


def main(argv=None) -> int:
    """Serve the two ZED streams until interrupted."""
    args = _parse_args(argv)
    wrist = exterior = None
    try:
        from artoo.cameras.zed import ZedCamera
        from artoo.hardware.contract import CameraFrame, HardwareFault

        wrist = _open(ZedCamera, args.wrist_serial, args.width, args.height)
        exterior = _open(ZedCamera, args.exterior_serial, args.width, args.height)
        handler = _make_handler(wrist, exterior, CameraFrame, HardwareFault, args.width, args.height)
        server = ThreadingHTTPServer((args.host, args.port), handler)
        print(f"camera bridge on http://{args.host}:{args.port}/frame", file=sys.stderr)
        server.serve_forever()
    except KeyboardInterrupt:
        return 0
    except Exception as exc:
        print(f"camera bridge failed: {exc}", file=sys.stderr)
        return 1
    finally:
        for camera in (wrist, exterior):
            if camera is not None:
                camera.close()
    return 0


def _parse_args(argv):
    parser = argparse.ArgumentParser(description="temporary ZED camera bridge for DROID")
    parser.add_argument("--wrist-serial", type=int, required=True)
    parser.add_argument("--exterior-serial", type=int, required=True)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--width", type=int, default=WIDTH)
    parser.add_argument("--height", type=int, default=HEIGHT)
    return parser.parse_args(argv)


def _open(camera_cls, serial: int, width: int, height: int):
    camera = camera_cls(serial=serial, width=width, height=height)
    fault = camera.open()
    if fault is not None:
        raise RuntimeError(f"camera {serial}: {fault.message}")
    return camera


def _make_handler(wrist, exterior, frame_cls, fault_cls, width: int, height: int):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802 (http.server API)
            if self.path == "/health":
                body = json.dumps({"ok": True, "cameras": ["wrist", "exterior"], "width": width, "height": height})
                self._send(200, body.encode("utf-8"), "application/json")
                return
            if self.path != "/frame":
                self._send(404, b"not found", "text/plain")
                return
            try:
                body = _payload(wrist, exterior, frame_cls, fault_cls)
            except RuntimeError as exc:
                self._send(503, str(exc).encode("utf-8"), "text/plain")
                return
            self._send(200, body, "application/octet-stream")

        def _send(self, status, body, content_type):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format, *args):
            return

    return Handler


def _payload(wrist, exterior, frame_cls, fault_cls) -> bytes:
    buffer = io.BytesIO()
    np.savez(
        buffer,
        wrist=_bgr(wrist, "wrist", frame_cls, fault_cls),
        exterior=_bgr(exterior, "exterior", frame_cls, fault_cls),
        t_capture_ns=np.int64(time.monotonic_ns()),
    )
    return buffer.getvalue()


def _bgr(camera, name: str, frame_cls, fault_cls) -> np.ndarray:
    frame = camera.read()
    if isinstance(frame, fault_cls):
        raise RuntimeError(f"{name}: {frame.message}")
    assert isinstance(frame, frame_cls)
    # DROID's client expects BGR and flips to RGB itself.
    return np.ascontiguousarray(frame.rgb[..., ::-1])


if __name__ == "__main__":
    sys.exit(main())
