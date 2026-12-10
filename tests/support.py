"""Offline doubles shared by the tests: robot, policy, clock, sleep, observations."""

from __future__ import annotations

import threading
from typing import Any, Dict, List, Mapping, Optional, Sequence

import numpy as np

from m3_policy.types import RobotObservation

IMAGE_HEIGHT = 180
IMAGE_WIDTH = 320
ACTION_SIZE = 8
JOINT_COUNT = 7


def make_observation(
    seed: int = 0,
    gripper: float = 0.5,
    joint_velocity: Optional[np.ndarray] = None,
    joint_target: Optional[np.ndarray] = None,
) -> RobotObservation:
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
        joint_velocity=joint_velocity,
        joint_target=joint_target,
    )


def make_chunk(rows: int = 15, value: float = 0.0, gripper: float = 0.0) -> np.ndarray:
    chunk = np.full((rows, ACTION_SIZE), value, dtype=np.float32)
    chunk[:, -1] = gripper
    return chunk


class FakeClock:
    """A monotonic clock: reads advance by ``step_s``; ``advance`` moves it directly."""

    def __init__(self, step_s: float = 0.0) -> None:
        self.now = 0.0
        self.step_s = step_s

    def __call__(self) -> float:
        value = self.now
        self.now += self.step_s
        return value

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakeSleep:
    """Record a sleep request and advance the injected clock instead of waiting."""

    def __init__(self, clock: FakeClock) -> None:
        self.clock = clock
        self.requests: List[float] = []

    def __call__(self, seconds: float) -> None:
        self.requests.append(seconds)
        self.clock.advance(seconds)


class FakePolicy:
    """A scripted policy: each ``infer`` returns the next chunk after a fake delay."""

    def __init__(
        self,
        chunks: Sequence[np.ndarray],
        metadata: Optional[Mapping[str, Any]] = None,
        clock: Optional[FakeClock] = None,
        infer_duration_s: float = 0.0,
    ) -> None:
        if not chunks:
            raise ValueError("at least one chunk is required")
        self.chunks = [np.asarray(chunk, dtype=np.float32) for chunk in chunks]
        self.calls = 0
        self.requests: List[Mapping[str, Any]] = []
        self._metadata = dict(metadata or {"checkpoint": "fake"})
        self._clock = clock
        self._infer_duration_s = infer_duration_s

    def infer(self, request: Mapping[str, Any]) -> Dict[str, np.ndarray]:
        self.requests.append(dict(request))
        if self._clock is not None:
            self._clock.advance(self._infer_duration_s)
        chunk = self.chunks[min(self.calls, len(self.chunks) - 1)]
        self.calls += 1
        return {"actions": chunk.copy()}

    def metadata(self) -> Mapping[str, Any]:
        return dict(self._metadata)


class GatedPolicy(FakePolicy):
    """A ``FakePolicy`` whose ``gate_call``-th inference blocks until released.

    RTC runs that inference on the worker thread, so a test can hold the future
    pending, drive the main loop, then release it and observe the switch.
    """

    def __init__(
        self,
        chunks: Sequence[np.ndarray],
        gate_call: int = 1,
        gate_timeout_s: float = 5.0,
        metadata: Optional[Mapping[str, Any]] = None,
    ) -> None:
        super().__init__(chunks, metadata=metadata)
        self.gate_call = gate_call
        self.gate_timeout_s = gate_timeout_s
        self.gate = threading.Event()
        self.started = threading.Event()
        self.finished = threading.Event()

    def infer(self, request: Mapping[str, Any]) -> Dict[str, np.ndarray]:
        index = self.calls
        self.requests.append(dict(request))
        self.calls += 1
        if index == self.gate_call:
            self.started.set()
            if not self.gate.wait(self.gate_timeout_s):
                raise RuntimeError("gated inference was never released")
        self.finished.set()
        chunk = self.chunks[min(index, len(self.chunks) - 1)]
        return {"actions": chunk.copy()}


class FakeRobot:
    """A ``RobotPort`` double: caches the last observation, records actions, injects failures."""

    def __init__(
        self,
        observations: Optional[Sequence[RobotObservation]] = None,
        warnings: Optional[Sequence[Sequence[str]]] = None,
        error_at_step: Optional[int] = None,
        clock: Optional[FakeClock] = None,
        observe_duration_s: float = 0.0,
        step_duration_s: float = 0.0,
    ) -> None:
        self._observations = list(observations or [])
        self._warnings = [list(step) for step in (warnings or [])]
        self._error_at_step = error_at_step
        self._clock = clock
        self._observe_duration_s = observe_duration_s
        self._step_duration_s = step_duration_s
        self._cursor = 0
        self._cache = self._observation(0)
        self.actions: List[np.ndarray] = []
        self.observe_times: List[float] = []
        self.resets = 0
        self.closed = False

    def reset(self) -> RobotObservation:
        self.resets += 1
        self._cache = self._next_observation()
        return self._cache

    def observe(self) -> RobotObservation:
        self.observe_times.append(self._clock() if self._clock is not None else 0.0)
        self._advance(self._observe_duration_s)
        return self._cache

    def step(self, action: np.ndarray, cycle_started_s: Optional[float] = None) -> RobotObservation:
        # cycle_started_s is a transitional shim: replay.run_replay still passes it (T2 owns replay.py).
        del cycle_started_s
        self.actions.append(np.asarray(action).copy())
        self._advance(self._step_duration_s)
        if self._error_at_step == len(self.actions):
            raise RuntimeError("injected station failure")
        self._cache = self._next_observation()
        return self._cache

    def drain_warnings(self) -> List[str]:
        if not self._warnings:
            return []
        return self._warnings.pop(0)

    def details(self) -> Dict[str, str]:
        return {"stack": "fake"}

    def close(self) -> None:
        self.closed = True

    def _next_observation(self) -> RobotObservation:
        observation = self._observation(self._cursor)
        self._cursor += 1
        return observation

    def _observation(self, index: int) -> RobotObservation:
        if index < len(self._observations):
            return self._observations[index]
        return make_observation(seed=index)

    def _advance(self, seconds: float) -> None:
        if self._clock is not None and seconds:
            self._clock.advance(seconds)
