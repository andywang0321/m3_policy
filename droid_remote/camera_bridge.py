#!/usr/bin/env python3
"""Read-only ZED camera bridge for the DROID client on a GPU machine.

Runs on ``bb8`` next to the arm and serves the two policy cameras as a single
``npz`` payload. The DROID client's ``MultiCameraWrapper`` is replaced by
``multi_camera_wrapper.py`` in this directory and pulls ``/frame`` at 15 Hz.
The bridge never touches the arm; the DROID NUC server owns it.

    /home/andy/neodroid/.venv/bin/python droid_remote/camera_bridge.py \
        --wrist-serial 14452055 --exterior-serial 23474280 \
        --host 0.0.0.0 --port 8765
"""

from __future__ import annotations

import argparse
import io
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from artoo.cameras.zed import ZedCamera
from artoo.hardware.contract import CameraFrame, HardwareFault

WIDTH = 320
HEIGHT = 180


def _open_camera(serial: int) -> ZedCamera:
    camera = ZedCamera(serial=serial, width=WIDTH, height=HEIGHT)
    fault = camera.open()
    if fault is not None:
        raise RuntimeError(f"camera {serial}: {fault.message}")
    return camera


def _read(camera: ZedCamera, name: str) -> np.ndarray:
    frame = camera.read()
    if isinstance(frame, HardwareFault):
        raise RuntimeError(f"{name}: {frame.message}")
    assert isinstance(frame, CameraFrame)
    # DROID's client-side ``main.py`` expects BGR and flips to RGB itself.
    return np.ascontiguousarray(frame.rgb[..., ::-1])


def _payload(wrist: ZedCamera, exterior: ZedCamera) -> bytes:
    buffer = io.BytesIO()
    np.savez(
        buffer,
        wrist=_read(wrist, "wrist"),
        exterior=_read(exterior, "exterior"),
        t_capture_ns=np.int64(time.monotonic_ns()),
    )
    return buffer.getvalue()


class Handler(BaseHTTPRequestHandler):
    wrist: ZedCamera
    exterior: ZedCamera

    def do_GET(self) -> None:  # noqa: N802 (http.server API)
        if self.path == "/health":
            self._send(200, json.dumps({"ok": True, "cameras": ["wrist", "exterior"]}).encode(), "application/json")
            return
        if self.path != "/frame":
            self._send(404, b"not found", "text/plain")
            return
        try:
            body = _payload(self.wrist, self.exterior)
        except RuntimeError as exc:
            self._send(503, str(exc).encode(), "text/plain")
            return
        self._send(200, body, "application/octet-stream")

    def _send(self, status: int, body: bytes, content_type: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format: str, *args: object) -> None:
        return


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="ZED camera bridge for the DROID client")
    parser.add_argument("--wrist-serial", type=int, required=True)
    parser.add_argument("--exterior-serial", type=int, required=True)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args(argv)
    wrist = exterior = None
    try:
        wrist = _open_camera(args.wrist_serial)
        exterior = _open_camera(args.exterior_serial)
        Handler.wrist, Handler.exterior = wrist, exterior
        server = ThreadingHTTPServer((args.host, args.port), Handler)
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


if __name__ == "__main__":
    sys.exit(main())
