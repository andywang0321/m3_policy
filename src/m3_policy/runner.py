"""The stack-independent rollout loop: observe, infer, act, observe, log."""

from __future__ import annotations

import time
from typing import Callable, List, Tuple

from .chunk import ActionChunkExecutor
from .transforms import build_policy_request, postprocess_action
from .types import EpisodeConfig, EpisodeResult, PolicyPort, RobotObservation, RobotPort, StepRecord

Clock = Callable[[], float]


def run_episode(
    robot: RobotPort,
    policy: PolicyPort,
    config: EpisodeConfig,
    clock: Clock = time.monotonic,
) -> EpisodeResult:
    """Run one reset-to-stop episode; expected failures become ``error``."""
    started = clock()
    records: List[StepRecord] = []
    executor = ActionChunkExecutor(policy, config.open_loop_horizon, clock=clock)
    error = None
    try:
        observation = robot.reset()
        for step in range(config.max_steps):
            observation, record = _cycle(observation, step, robot, executor, config, started, clock)
            records.append(record)
    except KeyboardInterrupt:
        raise
    except Exception as exc:  # expected station/policy failures become a result value
        error = f"{type(exc).__name__}: {exc}"
    return EpisodeResult(steps=tuple(records), duration_s=clock() - started, error=error)


def run_episodes(
    robot: RobotPort,
    policy: PolicyPort,
    configs: Tuple[EpisodeConfig, ...],
    clock: Clock = time.monotonic,
) -> List[EpisodeResult]:
    """Run several episodes in sequence, reusing the policy server connection."""
    return [run_episode(robot, policy, config, clock=clock) for config in configs]


def _cycle(
    observation: RobotObservation,
    step: int,
    robot: RobotPort,
    executor: ActionChunkExecutor,
    config: EpisodeConfig,
    started: float,
    clock: Clock,
) -> Tuple[RobotObservation, StepRecord]:
    cycle_started = clock()
    request = build_policy_request(observation, config.prompt)
    action, infer_ms = executor.act(request)
    action = postprocess_action(action)
    step_started = clock()
    # The official adapter paces its 15 Hz period from the cycle start, so
    # inference time is part of the period (as in openpi's DROID loop); the
    # neodroid adapter ignores this value because the station owns the cadence.
    next_observation = robot.step(action, cycle_started)
    step_ms = (clock() - step_started) * 1000.0
    warnings = tuple(robot.drain_warnings())
    record = StepRecord(
        step=step,
        t_wall_s=cycle_started - started,
        inferred=infer_ms is not None,
        policy_infer_ms=0.0 if infer_ms is None else infer_ms,
        step_ms=step_ms,
        action=tuple(float(value) for value in action),
        joint_position=tuple(float(value) for value in observation.joint_position),
        gripper_position=float(observation.gripper_position),
        warnings=warnings,
    )
    return next_observation, record
