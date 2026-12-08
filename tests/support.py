"""Offline doubles shared by the tests: robot, policy, clock, observations."""

from __future__ import annotations

from typing import Any, Dict, List, Mapping, Optional, Sequence

import numpy as np

from m3_policy.types import RobotObservation

IMAGE_HEIGHT = 180
IMAGE_WIDTH = 320
ACTION_SIZE = 8
JOINT_COUNT = 7


def make_observation(seed: int = 0, gripper: float = 0.5) -> RobotObservation:
    """A stack-independent observation with distinguishable images."""
    exterior = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype=np.uint8)
    exterior[..., 0] = seed % 256
    wrist = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype=np.uint8)
    wrist[..., 1] = seed % 256
    return RobotObservation(
        wrist_image=wrist,
        exterior_image=exterior,
        joint_position=np.full((JOINT_COUNT,), float(seed) / 10.0, dtype=np.float32),
        gripper_position=gripper,
    )


def make_chunk(rows: int = 15, value: float = 0.0, gripper: float = 0.0) -> np.ndarray:
    chunk = np.full((rows, ACTION_SIZE), value, dtype=np.float32)
    chunk[:, -1] = gripper
    return chunk


class FakeClock:
    """A monotonic clock that advances by a fixed step on every read."""

    def __init__(self, step_s: float = 0.01) -> None:
        self.now = 0.0
        self.step_s = step_s

    def __call__(self) -> float:
        value = self.now
        self.now += self.step_s
        return value


class FakePolicy:
    """A scripted policy: each ``infer`` returns the next chunk."""

    def __init__(self, chunks: Sequence[np.ndarray], metadata: Optional[Mapping[str, Any]] = None) -> None:
        if not chunks:
            raise ValueError("at least one chunk is required")
        self.chunks = [np.asarray(chunk, dtype=np.float32) for chunk in chunks]
        self.calls = 0
        self.requests: List[Mapping[str, Any]] = []
        self._metadata = dict(metadata or {"checkpoint": "fake"})

    def infer(self, request: Mapping[str, Any]) -> Dict[str, np.ndarray]:
        self.requests.append(dict(request))
        chunk = self.chunks[min(self.calls, len(self.chunks) - 1)]
        self.calls += 1
        return {"actions": chunk.copy()}

    def metadata(self) -> Mapping[str, Any]:
        return dict(self._metadata)


class FakeRobot:
    """A ``RobotPort`` double that records actions and can inject a failure."""

    def __init__(
        self,
        observations: Optional[Sequence[RobotObservation]] = None,
        warnings: Optional[Sequence[Sequence[str]]] = None,
        error_at_step: Optional[int] = None,
    ) -> None:
        self._observations = list(observations or [])
        self._warnings = [list(step) for step in (warnings or [])]
        self._error_at_step = error_at_step
        self.actions: List[np.ndarray] = []
        self.cycle_starts: List[float] = []
        self.resets = 0
        self.closed = False

    def reset(self) -> RobotObservation:
        self.resets += 1
        return self._observation(0)

    def step(self, action: np.ndarray, cycle_started_s: float) -> RobotObservation:
        self.actions.append(np.asarray(action).copy())
        self.cycle_starts.append(cycle_started_s)
        count = len(self.actions)
        if self._error_at_step == count:
            raise RuntimeError("injected station failure")
        return self._observation(count)

    def drain_warnings(self) -> List[str]:
        if not self._warnings:
            return []
        return self._warnings.pop(0)

    def details(self) -> Dict[str, str]:
        return {"stack": "fake"}

    def close(self) -> None:
        self.closed = True

    def _observation(self, index: int) -> RobotObservation:
        if index < len(self._observations):
            return self._observations[index]
        return make_observation(seed=index)
