"""The stack-independent rollout loop: observe, infer, act, pace, record.

One cycle is openpi's DROID iteration: the observation is taken at the start of
the paced period, so the command-to-command interval is
``max(1/control_hz, observe + infer + apply)``. An inference overrun is not
compensated by shortening the next hold.
"""

from __future__ import annotations

import math
import time
from dataclasses import replace
from typing import Callable, List, Optional, Tuple

import numpy as np

from .chunk import create_executor
from .transforms import build_policy_request, postprocess_action
from .types import (
    JOINT_COUNT,
    ChunkExecutorPort,
    EpisodeConfig,
    EpisodeResult,
    PolicyPort,
    RobotObservation,
    RobotPort,
    StepRecord,
)

Clock = Callable[[], float]
Sleep = Callable[[float], None]

HOLD_FRACTION = 0.2


def run_episode(
    robot: RobotPort,
    policy: PolicyPort,
    config: EpisodeConfig,
    clock: Clock = time.monotonic,
    *,
    sleep: Sleep = time.sleep,
) -> EpisodeResult:
    """Run one reset-to-stop episode; expected failures become ``error``."""
    started = clock()
    records: List[StepRecord] = []
    period_s = 1.0 / config.control_hz
    executor = create_executor(policy, config.open_loop_horizon, config.loop, config.ensembling, clock=clock)
    previous_apply_s = math.nan
    error = None
    try:
        robot.reset()
        for step in range(config.max_steps):
            record, previous_apply_s, observation = _cycle(
                robot, executor, config, step, started, previous_apply_s, period_s, clock, sleep
            )
            _backfill_measured_target(records, observation)
            records.append(record)
    except KeyboardInterrupt:
        raise
    except Exception as exc:  # expected station/policy failures become a result value
        error = f"{type(exc).__name__}: {exc}"
    finally:
        executor.close()
    return EpisodeResult(steps=tuple(records), duration_s=clock() - started, error=error)


def run_episodes(
    robot: RobotPort,
    policy: PolicyPort,
    configs: Tuple[EpisodeConfig, ...],
    clock: Clock = time.monotonic,
    *,
    sleep: Sleep = time.sleep,
) -> List[EpisodeResult]:
    """Run several episodes in sequence, reusing the policy server connection."""
    return [run_episode(robot, policy, config, clock, sleep=sleep) for config in configs]


def _cycle(
    robot: RobotPort,
    executor: ChunkExecutorPort,
    config: EpisodeConfig,
    step: int,
    started_s: float,
    previous_apply_s: float,
    period_s: float,
    clock: Clock,
    sleep: Sleep,
) -> Tuple[StepRecord, float, RobotObservation]:
    cycle_started_s = clock()
    observation = robot.observe()
    action, infer_ms = executor.act(build_policy_request(observation, config.prompt))
    action = postprocess_action(action)
    t_apply_s = clock()
    robot.step(action)
    step_ms = (clock() - t_apply_s) * 1000.0
    warnings = tuple(robot.drain_warnings())
    _sleep_until_period_end(cycle_started_s, period_s, clock, sleep)
    record = StepRecord(
        step=step,
        t_wall_s=cycle_started_s - started_s,
        inferred=infer_ms is not None,
        policy_infer_ms=0.0 if infer_ms is None else infer_ms,
        step_ms=step_ms,
        action=tuple(float(value) for value in action),
        joint_position=tuple(float(value) for value in observation.joint_position),
        gripper_position=float(observation.gripper_position),
        warnings=warnings,
        t_apply_s=t_apply_s - started_s,
        hold_prev_ms=_hold_prev_ms(previous_apply_s, t_apply_s),
        joint_velocity=_optional_vector(observation.joint_velocity),
        joint_target=_reconstruct_target(observation.joint_position, action),
    )
    return record, t_apply_s, observation


def _sleep_until_period_end(cycle_started_s: float, period_s: float, clock: Clock, sleep: Sleep) -> None:
    """Pace the iteration to one command period; an overrun does not sleep."""
    remaining_s = period_s - (clock() - cycle_started_s)
    if remaining_s > 0:
        sleep(remaining_s)


def _hold_prev_ms(previous_apply_s: float, t_apply_s: float) -> float:
    """Milliseconds since the previous command was applied; ``-1`` on the first row."""
    if math.isnan(previous_apply_s):
        return -1.0
    return (t_apply_s - previous_apply_s) * 1000.0


def _optional_vector(values: Optional[np.ndarray]) -> Tuple[float, ...]:
    if values is None:
        return ()
    return tuple(float(value) for value in values)


def _backfill_measured_target(records: List[StepRecord], observation: RobotObservation) -> None:
    """Replace the previous row's reconstructed target with the one measured since it.

    The observation at the start of cycle ``k`` is the station's response to
    command ``k - 1``, so only the previous row may use it; the current row
    always reconstructs, and the last row stays reconstructed because no later
    observation exists. The reset observation is never backfilled (no records).
    """
    measured = observation.joint_target
    if measured is None or not records:
        return
    records[-1] = replace(records[-1], joint_target=tuple(float(value) for value in measured))


def _reconstruct_target(joint_position: np.ndarray, action: np.ndarray) -> Tuple[float, ...]:
    """DROID's relative law: ``q_d = q + 0.2 * v / max(1, max|v|)``."""
    velocity = np.asarray(action, dtype=np.float64)[:JOINT_COUNT]
    scale = max(1.0, float(np.max(np.abs(velocity))))
    target = np.asarray(joint_position, dtype=np.float64) + HOLD_FRACTION * velocity / scale
    return tuple(float(value) for value in target)
