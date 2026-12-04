"""Drop-in replacement for DROID's ``MultiCameraWrapper`` that pulls frames from
the ``camera_bridge.py`` service on ``bb8`` instead of opening local ZEDs.

Install at
``/app/droid/camera_utils/wrappers/multi_camera_wrapper.py`` inside the DROID
client container. It deliberately has no ``pyzed`` import, so the client can run
without the ZED SDK or a local GPU.

Set ``DROID_CAMERA_BRIDGE_URL`` (default ``http://10.42.0.1:8765/frame``).
Frames are BGR, matching the DROID client's existing ``main.py`` channel flip.
"""

from __future__ import annotations

import io
import os
import urllib.request
from typing import Any

import numpy as np

DEFAULT_URL = "http://10.42.0.1:8765/frame"


class _DummyCamera:
    """The small camera object ``RobotEnv.get_observation`` expects."""

    def __init__(self, key: str) -> None:
        self.serial_number = key
        self.high_res_calibration = False
        self.current_mode = "trajectory"

    def get_intrinsics(self) -> dict[str, Any]:
        return {}

    def set_reading_parameters(self, **_: Any) -> None:
        return

    def set_trajectory_mode(self) -> None:
        self.current_mode = "trajectory"

    def set_calibration_mode(self) -> None:
        self.current_mode = "calibration"

    def enable_advanced_calibration(self) -> None:
        self.high_res_calibration = True

    def disable_advanced_calibration(self) -> None:
        self.high_res_calibration = False

    def disable_camera(self) -> None:
        self.current_mode = "disabled"

    def is_running(self) -> bool:
        return self.current_mode != "disabled"


class MultiCameraWrapper:
    """The DROID camera wrapper backed by the remote ZED bridge."""

    def __init__(self, camera_kwargs: dict[str, Any] | None = None) -> None:
        del camera_kwargs
        self.url = os.environ.get("DROID_CAMERA_BRIDGE_URL", DEFAULT_URL)
        self.camera_dict = {"wrist": _DummyCamera("wrist"), "exterior": _DummyCamera("exterior")}

    def _fetch(self) -> tuple[np.ndarray, np.ndarray]:
        try:
            with urllib.request.urlopen(self.url, timeout=2.0) as response:
                body = response.read()
        except OSError as exc:
            raise RuntimeError(f"camera bridge {self.url} unavailable: {exc}") from exc
        try:
            with np.load(io.BytesIO(body)) as data:
                return np.asarray(data["wrist"]), np.asarray(data["exterior"])
        except Exception as exc:
            raise RuntimeError(f"camera bridge returned an invalid frame: {exc}") from exc

    def read_cameras(self) -> tuple[dict[str, dict[str, np.ndarray]], dict[str, int]]:
        wrist, exterior = self._fetch()
        return {"image": {"wrist_left": wrist, "exterior_left": exterior}}, {}

    def get_camera(self, camera_id: str) -> _DummyCamera:
        return self.camera_dict[camera_id]

    def set_trajectory_mode(self) -> None:
        for camera in self.camera_dict.values():
            camera.set_trajectory_mode()

    def enable_advanced_calibration(self) -> None:
        for camera in self.camera_dict.values():
            camera.enable_advanced_calibration()

    def disable_advanced_calibration(self) -> None:
        for camera in self.camera_dict.values():
            camera.disable_advanced_calibration()

    def set_calibration_mode(self, cam_id: str) -> None:
        for key, camera in self.camera_dict.items():
            if key == cam_id:
                camera.set_calibration_mode()
            else:
                camera.disable_camera()

    def start_recording(self, recording_folderpath: str) -> None:
        del recording_folderpath

    def stop_recording(self) -> None:
        return

    def disable_cameras(self) -> None:
        for camera in self.camera_dict.values():
            camera.disable_camera()
