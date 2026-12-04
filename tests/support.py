"""Offline fakes shared by the tests: a station robot, observations, policies."""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import numpy as np
from threepio import Disconnected

IMAGE_HEIGHT = 180
IMAGE_WIDTH = 320
ACTION_SIZE = 8


def make_observation(seed: int = 0) -> dict[str, Any]:
    """A station-shaped observation: two RGB8 images, state, and diagnostics."""
    exterior = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype=np.uint8)
    exterior[..., 0] = seed % 256
    wrist = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype=np.uint8)
    wrist[..., 1] = seed % 256
    return {
        "observation/exterior_image_1_left": exterior,
        "observation/wrist_image_left": wrist,
        "observation/joint_position": np.zeros((7,), dtype=np.float32),
        "observation/gripper_position": np.zeros((1,), dtype=np.float32),
        "neodroid/tick": seed,
        "neodroid/dt_ns": 66_666_667,
    }


def make_chunk(rows: int = 15, value: float = 0.0, gripper: float = 0.0) -> np.ndarray:
    chunk = np.full((rows, ACTION_SIZE), value, dtype=np.float64)
    chunk[:, -1] = gripper
    return chunk


class FakeRobot:
    """A ``RobotPort`` double that records actions and injects expected failures."""

    def __init__(
        self,
        spec: dict[str, Any] | None = None,
        warnings: Sequence[str] = (),
        error_at_step: int | None = None,
        error: BaseException | None = None,
        interrupt_at_step: int | None = None,
        reset_error: BaseException | None = None,
    ) -> None:
        self.spec_data = spec or {"achieved_rate_hz": 15.0, "tick_jitter_ms": 0.5}
        self.actions: list[np.ndarray] = []
        self.resets = 0
        self.closed = False
        self.observations: list[dict[str, Any]] = []
        self._warnings = list(warnings)
        self._pending_warnings: list[str] = []
        self._error_at_step = error_at_step
        self._error = error or Disconnected("station lost")
        self._interrupt_at_step = interrupt_at_step
        self._reset_error = reset_error

    def reset(self) -> dict[str, Any]:
        self.resets += 1
        if self._reset_error is not None:
            raise self._reset_error
        observation = make_observation(seed=self.resets)
        self.observations.append(observation)
        return observation

    def step(self, action: object = None) -> dict[str, Any]:
        self.actions.append(np.asarray(action, dtype=np.float64))
        count = len(self.actions)
        if self._interrupt_at_step == count:
            raise KeyboardInterrupt
        if self._error_at_step == count:
            raise self._error
        if self._warnings:
            self._pending_warnings.append(self._warnings.pop(0))
        observation = make_observation(seed=100 + count)
        self.observations.append(observation)
        return observation

    def spec(self) -> dict[str, Any]:
        return dict(self.spec_data)

    @property
    def last_warnings(self) -> list[str]:
        warnings, self._pending_warnings = self._pending_warnings, []
        return warnings

    def close(self) -> None:
        self.closed = True

    def __enter__(self) -> FakeRobot:
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()


class ChunkPolicy:
    """A scripted policy double: each ``infer`` returns the next fixed chunk."""

    def __init__(self, chunks: Sequence[np.ndarray]) -> None:
        if not chunks:
            raise ValueError("at least one chunk is required")
        self.chunks = [np.asarray(chunk, dtype=np.float64) for chunk in chunks]
        self.calls = 0
        self.observations: list[dict[str, Any]] = []

    def infer(self, observation: dict[str, Any]) -> dict[str, np.ndarray]:
        self.observations.append(dict(observation))
        chunk = self.chunks[min(self.calls, len(self.chunks) - 1)]
        self.calls += 1
        return {"actions": chunk.copy()}


class FakeClock:
    """A monotonic clock that advances by a fixed step on every read."""

    def __init__(self, step_s: float = 0.001, start_s: float = 0.0) -> None:
        self._now = start_s
        self._step = step_s

    def __call__(self) -> float:
        value = self._now
        self._now += self._step
        return value
