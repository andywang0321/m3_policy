"""Optional JPEG frame capture: one exterior+wrist tile per saved frame.

The video is only for shuffled human review; it carries no stack labels. Frames
are saved at roughly 10 Hz by throttling ``capture`` with a monotonic clock.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .observation import IMAGE_CHANNELS, ObservationError
from .runner import RobotPort

EXTERIOR_KEY = "observation/exterior_image_1_left"
WRIST_KEY = "observation/wrist_image_left"
DEFAULT_INTERVAL_S = 0.1
JPEG_QUALITY = 80


def combined_frame(observation: Mapping[str, Any]) -> np.ndarray:
    """Stack the exterior image left of the wrist image into one RGB frame."""
    exterior = _image(observation, EXTERIOR_KEY)
    wrist = _image(observation, WRIST_KEY)
    if exterior.shape[0] != wrist.shape[0]:
        raise ObservationError(f"{EXTERIOR_KEY} and {WRIST_KEY} must share a height")
    return np.concatenate([exterior, wrist], axis=1)


class FrameRecorder:
    """Write throttled combined JPEG frames into ``directory``."""

    def __init__(
        self,
        directory: Path | str,
        interval_s: float = DEFAULT_INTERVAL_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if interval_s <= 0:
            raise ValueError("interval_s must be positive")
        self.directory = Path(directory)
        self._interval_s = interval_s
        self._clock = clock
        self._last_capture = -math.inf
        self.frames_written = 0

    def capture(self, observation: Mapping[str, Any]) -> bool:
        """Save a frame if the interval elapsed; return whether one was written."""
        now = self._clock()
        if now - self._last_capture < self._interval_s:
            return False
        self.directory.mkdir(parents=True, exist_ok=True)
        path = self.directory / f"frame_{self.frames_written:05d}.jpg"
        Image.fromarray(combined_frame(observation)).save(path, format="JPEG", quality=JPEG_QUALITY)
        self._last_capture = now
        self.frames_written += 1
        return True


class FrameRecordingRobot:
    """A ``RobotPort`` decorator that records the observation returned by each call."""

    def __init__(self, robot: RobotPort, recorder: FrameRecorder) -> None:
        self._robot = robot
        self._recorder = recorder

    def reset(self) -> dict[str, Any]:
        observation = self._robot.reset()
        self._recorder.capture(observation)
        return observation

    def step(self, action: object = None) -> dict[str, Any]:
        observation = self._robot.step(action)
        self._recorder.capture(observation)
        return observation

    def spec(self) -> dict[str, Any]:
        return self._robot.spec()

    @property
    def last_warnings(self) -> list[str]:
        return self._robot.last_warnings

    def __enter__(self) -> FrameRecordingRobot:
        return self

    def __exit__(self, *exc_info: object) -> None:
        self._robot.__exit__(*exc_info)


def _image(observation: Mapping[str, Any], key: str) -> np.ndarray:
    image = observation.get(key)
    if not isinstance(image, np.ndarray):
        raise ObservationError(f"observation image {key!r} is missing")
    if image.ndim != 3 or image.shape[2] != IMAGE_CHANNELS or image.dtype != np.uint8:
        raise ObservationError(f"observation image {key!r} must be uint8 (H, W, 3)")
    return image
