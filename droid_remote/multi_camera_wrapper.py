"""Drop-in DROID ``MultiCameraWrapper`` backed by the temporary camera bridge.

Mounted over ``/app/droid/camera_utils/wrappers/multi_camera_wrapper.py`` in
the official DROID client container. It deliberately does not import ``pyzed``:
the ZEDs live on ``bb8`` and are served by ``bb8/camera_bridge.py``.
"""

import io
import os
import urllib.request
from typing import Any, Dict, Optional

import numpy as np

DEFAULT_URL = "http://10.42.0.1:8765/frame"
FRAME_HEIGHT = 180
FRAME_WIDTH = 320


class _DummyCamera:
    """The small camera object DROID's ``RobotEnv`` expects."""

    def __init__(self, key: str) -> None:
        self.serial_number = key
        self.high_res_calibration = False
        self.current_mode = "trajectory"

    def get_intrinsics(self) -> Dict[str, Any]:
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

    def start_recording(self, filename: str) -> None:
        del filename

    def stop_recording(self) -> None:
        return


class MultiCameraWrapper:
    """DROID camera wrapper that pulls two BGR frames from the bridge."""

    def __init__(self, camera_kwargs: Optional[Dict[str, Any]] = None) -> None:
        del camera_kwargs
        self.url = os.environ.get("DROID_CAMERA_BRIDGE_URL", DEFAULT_URL)
        self.camera_dict = {"wrist": _DummyCamera("wrist"), "exterior": _DummyCamera("exterior")}

    def _fetch(self) -> Dict[str, np.ndarray]:
        try:
            with urllib.request.urlopen(self.url, timeout=2.0) as response:
                body = response.read()
        except OSError as exc:
            raise RuntimeError(f"camera bridge {self.url} unavailable: {exc}") from exc
        try:
            with np.load(io.BytesIO(body)) as data:
                wrist = np.asarray(data["wrist"])
                exterior = np.asarray(data["exterior"])
        except Exception as exc:
            raise RuntimeError(f"camera bridge returned an invalid frame: {exc}") from exc
        _validate("wrist", wrist)
        _validate("exterior", exterior)
        return {"wrist_left": wrist, "exterior_left": exterior}

    def read_cameras(self):
        return {"image": self._fetch()}, {}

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


def _validate(name: str, image: np.ndarray) -> None:
    if image.shape != (FRAME_HEIGHT, FRAME_WIDTH, 3) or image.dtype != np.uint8:
        raise RuntimeError(f"camera bridge {name} frame must be uint8 (180, 320, 3), got {image.shape} {image.dtype}")
