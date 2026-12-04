"""The episode loop: reset, build a request, act, step, and record what happened.

Expected runtime failures (station errors, malformed observations or actions,
policy errors, Ctrl+C) are returned inside ``EpisodeResult`` instead of raised.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any, Protocol

import numpy as np
from threepio import ChunkedPolicy
from threepio.exceptions import ThreepioError

from .actions import ActionError, postprocess_action
from .observation import ObservationError, build_policy_request
from .policy import PolicyError, PolicyPort

Observation = Mapping[str, Any]
Clock = Callable[[], float]
ABORT_INTERRUPTED = "interrupted"


class RobotPort(Protocol):
    """The narrow station surface the runner needs."""

    def reset(self) -> dict[str, Any]: ...

    def step(self, action: object = None) -> dict[str, Any]: ...

    def spec(self) -> dict[str, Any]: ...

    @property
    def last_warnings(self) -> list[str]: ...

    def __enter__(self) -> RobotPort: ...

    def __exit__(self, *exc_info: object) -> None: ...


@dataclass(frozen=True)
class EpisodeConfig:
    prompt: str
    max_steps: int = 600
    open_loop_horizon: int = 8
    prefetch: bool = True

    def __post_init__(self) -> None:
        if not isinstance(self.prompt, str) or not self.prompt:
            raise ValueError("prompt must be a non-empty string")
        if self.max_steps < 1:
            raise ValueError("max_steps must be positive")
        if self.open_loop_horizon < 1:
            raise ValueError("open_loop_horizon must be positive")


@dataclass(frozen=True)
class EpisodeResult:
    steps: int
    actions: tuple[np.ndarray, ...]
    policy_latency_ms: tuple[float, ...]
    step_latency_ms: tuple[float, ...]
    warnings: tuple[str, ...]
    aborted: bool
    abort_reason: str | None
    duration_s: float


def run_episode(
    robot: RobotPort,
    policy: PolicyPort,
    config: EpisodeConfig,
    clock: Clock = time.perf_counter,
) -> EpisodeResult:
    """Run one reset-to-stop episode and return its result, never raising expected failures."""
    started = clock()
    timed_policy = _TimedPolicy(policy, clock)
    driver = _EpisodeDriver(robot, config, clock)
    abort_reason: str | None = None
    try:
        chunked = ChunkedPolicy(timed_policy, horizon=config.open_loop_horizon, prefetch=config.prefetch)
        with chunked:
            driver.drive(chunked)
    except (ThreepioError, ActionError, ObservationError, PolicyError) as exc:
        abort_reason = _reason(exc)
    except KeyboardInterrupt:
        abort_reason = ABORT_INTERRUPTED
    return driver.result(timed_policy.latencies_ms, clock() - started, abort_reason)


class _TimedPolicy:
    def __init__(self, policy: PolicyPort, clock: Clock) -> None:
        self._policy = policy
        self._clock = clock
        self.latencies_ms: list[float] = []

    def infer(self, observation: Observation) -> Any:
        started = self._clock()
        try:
            return self._policy.infer(observation)
        finally:
            self.latencies_ms.append((self._clock() - started) * 1000.0)


class _EpisodeDriver:
    def __init__(self, robot: RobotPort, config: EpisodeConfig, clock: Clock) -> None:
        self._robot = robot
        self._config = config
        self._clock = clock
        self._steps = 0
        self._actions: list[np.ndarray] = []
        self._step_latency_ms: list[float] = []
        self._warnings: list[str] = []

    def drive(self, chunked: ChunkedPolicy) -> None:
        observation = self._robot.reset()
        self._drain_warnings()
        while self._steps < self._config.max_steps:
            request = build_policy_request(observation, self._config.prompt)
            started = self._clock()
            action = postprocess_action(chunked.act(request))
            observation = self._robot.step(action)
            self._step_latency_ms.append((self._clock() - started) * 1000.0)
            self._actions.append(action)
            self._steps += 1
            self._drain_warnings()

    def result(self, latency_ms: list[float], duration_s: float, abort_reason: str | None) -> EpisodeResult:
        return EpisodeResult(
            steps=self._steps,
            actions=tuple(self._actions),
            policy_latency_ms=tuple(latency_ms),
            step_latency_ms=tuple(self._step_latency_ms),
            warnings=tuple(self._warnings),
            aborted=abort_reason is not None,
            abort_reason=abort_reason,
            duration_s=duration_s,
        )

    def _drain_warnings(self) -> None:
        self._warnings.extend(self._robot.last_warnings)


def _reason(exc: BaseException) -> str:
    return f"{type(exc).__name__}: {exc}"
