"""Replay a logged action sequence on either robot stack, without a policy.

The point is an A/B diagnostic for the hover behaviour: take a ``steps.csv``
from one stack, reset the other stack to the DROID pose, replay the logged
actions, and compare the realized joint traces. The relative recipe (default)
sends the logged action verbatim, so the station applies DROID's
``q + 0.2 * v / max(1, max|v|)`` law. ``--track-target`` rebuilds the source's
absolute target and sends the velocity that reaches it (the M2b recipe). The
pacing is apply-to-apply: the next command's observation is inside the hold.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from statistics import median
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .manifest import new_run_dir, write_steps_csv
from .types import JOINT_COUNT, RobotObservation, RobotPort, StepRecord

HOLD_FRACTION = 0.2
DEFAULT_HOLD_MS = 66.667
MIN_SOURCE_HOLD_S = 0.001
MAX_SOURCE_HOLD_S = 0.5
ACTION_COLUMNS = tuple(f"action_{index}" for index in range(8))
JOINT_COLUMNS = tuple(f"joint_{index}" for index in range(JOINT_COUNT))
Clock = Callable[[], float]
Sleep = Callable[[float], None]


@dataclass(frozen=True)
class ReplayAction:
    step: int
    action: Tuple[float, ...]
    joint_position: Optional[Tuple[float, ...]] = None
    t_wall_s: Optional[float] = None
    policy_infer_ms: Optional[float] = None


@dataclass(frozen=True)
class ReplayResult:
    steps: Tuple[StepRecord, ...]
    duration_s: float
    error: Optional[str]
    pace: str = "fixed"
    source_holds_ms: Optional[Tuple[float, ...]] = None
    source_holds_clipped: bool = False


@dataclass(frozen=True)
class _Pacing:
    pace: str
    holds_s: Tuple[Optional[float], ...]
    source_holds_ms: Optional[Tuple[float, ...]]
    clipped: bool


RobotFactory = Callable[[str, argparse.Namespace], RobotPort]


def read_actions(path: Path) -> Tuple[ReplayAction, ...]:
    """Read ``step`` and ``action_0..7`` in file order; timing and q columns are optional."""
    with Path(path).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or ()
        missing = [column for column in ("step",) + ACTION_COLUMNS if column not in fields]
        if missing:
            raise ValueError(f"steps CSV is missing columns: {', '.join(missing)}")
        has_timing = all(column in fields for column in ("t_wall_s", "policy_infer_ms"))
        has_joints = all(column in fields for column in JOINT_COLUMNS)
        actions = []
        for row in reader:
            values = tuple(float(row[column]) for column in ACTION_COLUMNS)
            if not all(np.isfinite(value) for value in values):
                raise ValueError("steps CSV contains a non-finite action")
            joints = tuple(float(row[column]) for column in JOINT_COLUMNS) if has_joints else None
            t_wall_s = policy_infer_ms = None
            if has_timing:
                t_wall_s = float(row["t_wall_s"])
                policy_infer_ms = float(row["policy_infer_ms"])
                if not (np.isfinite(t_wall_s) and np.isfinite(policy_infer_ms)):
                    raise ValueError("steps CSV contains a non-finite timing value")
            actions.append(ReplayAction(int(row["step"]), values, joints, t_wall_s, policy_infer_ms))
    return tuple(actions)


def run_replay(
    robot: RobotPort,
    actions: Sequence[ReplayAction],
    clock: Clock = time.monotonic,
    *,
    sleep: Sleep = time.sleep,
    pace: str = "source",
    hold_ms: float = DEFAULT_HOLD_MS,
    track_target: bool = False,
) -> ReplayResult:
    """Reset once, then replay every action at the requested pace; failures stay values."""
    pacing = _resolve_pacing(pace, actions, hold_ms)
    started_s = clock()
    records, error = _run_steps(robot, actions, pacing, track_target, clock, sleep, started_s)
    return ReplayResult(
        steps=tuple(records),
        duration_s=clock() - started_s,
        error=error,
        pace=pacing.pace,
        source_holds_ms=pacing.source_holds_ms,
        source_holds_clipped=pacing.clipped,
    )


def _resolve_pacing(pace: str, actions: Sequence[ReplayAction], hold_ms: float) -> _Pacing:
    if pace not in ("source", "fixed"):
        raise ValueError(f"unknown pace: {pace!r}")
    if pace == "source" and any(item.t_wall_s is None or item.policy_infer_ms is None for item in actions):
        print("replay: source CSV has no t_wall_s/policy_infer_ms; falling back to fixed pace", flush=True)
        pace = "fixed"
    if pace == "fixed":
        return _Pacing("fixed", (hold_ms / 1000.0,) * (len(actions) - 1) + (None,), None, False)
    raw = [_applied_s(later) - _applied_s(earlier) for earlier, later in zip(actions, actions[1:])]
    holds = tuple(min(max(hold, MIN_SOURCE_HOLD_S), MAX_SOURCE_HOLD_S) for hold in raw)
    clipped = any(hold != bounded for hold, bounded in zip(raw, holds))
    return _Pacing("source", holds + (None,), tuple(hold * 1000.0 for hold in holds), clipped)


def _applied_s(item: ReplayAction) -> float:
    assert item.t_wall_s is not None and item.policy_infer_ms is not None
    return item.t_wall_s + item.policy_infer_ms / 1000.0


def _run_steps(
    robot: RobotPort,
    actions: Sequence[ReplayAction],
    pacing: _Pacing,
    track_target: bool,
    clock: Clock,
    sleep: Sleep,
    started_s: float,
) -> Tuple[List[StepRecord], Optional[str]]:
    records: List[StepRecord] = []
    error = None
    try:
        robot.reset()
        observation = robot.observe()
        observed_s = clock()
        previous_apply_s = math.nan
        for index, item in enumerate(actions):
            pre_observation = observation
            command = _sent_command(item, pre_observation, track_target)
            t_wall_s = observed_s - started_s
            apply_s = clock()
            apply_relative_s = apply_s - started_s
            robot.step(command)
            step_ms = (clock() - apply_s) * 1000.0
            warnings = tuple(robot.drain_warnings())
            observation = robot.observe()
            observed_s = clock()
            hold_s = pacing.holds_s[index]
            if hold_s is not None:
                remaining_s = apply_s + hold_s - clock()
                if remaining_s > 0:
                    sleep(remaining_s)
            velocity = pre_observation.joint_velocity
            target = _relative_target(pre_observation.joint_position, command)
            records.append(
                StepRecord(
                    step=item.step,
                    t_wall_s=t_wall_s,
                    inferred=False,
                    policy_infer_ms=0.0,
                    step_ms=step_ms,
                    action=tuple(float(value) for value in command),
                    joint_position=tuple(float(value) for value in pre_observation.joint_position),
                    gripper_position=float(pre_observation.gripper_position),
                    warnings=warnings,
                    t_apply_s=apply_relative_s,
                    hold_prev_ms=_hold_prev_ms(previous_apply_s, apply_relative_s),
                    joint_velocity=() if velocity is None else tuple(float(value) for value in velocity),
                    joint_target=tuple(float(value) for value in target),
                )
            )
            previous_apply_s = apply_relative_s
    except KeyboardInterrupt:
        raise
    except Exception as exc:  # expected station failures become a result value
        error = f"{type(exc).__name__}: {exc}"
    return records, error


def _hold_prev_ms(previous_apply_s: float, apply_s: float) -> float:
    """Milliseconds since the previous command was applied; ``-1`` on the first row."""
    return -1.0 if math.isnan(previous_apply_s) else (apply_s - previous_apply_s) * 1000.0


def _sent_command(item: ReplayAction, observation: RobotObservation, track_target: bool) -> np.ndarray:
    """The action to send: the source row, or the velocity that reaches its absolute target."""
    source = np.asarray(item.action, dtype=np.float64)
    if not track_target:
        return source
    if item.joint_position is None:
        raise ValueError("--track-target needs joint_0..6 columns in the source steps.csv")
    reference = _relative_target(np.asarray(item.joint_position), source)
    observed = np.asarray(observation.joint_position, dtype=np.float64)
    velocity = np.clip((reference - observed) / HOLD_FRACTION, -1.0, 1.0)
    return np.concatenate([velocity, [float(source[-1])]])


def _relative_target(joint_position: np.ndarray, action: np.ndarray) -> np.ndarray:
    """DROID's relative law: ``q_d = q + 0.2 * v / max(1, max|v|)``."""
    velocity = np.asarray(action, dtype=np.float64)[:JOINT_COUNT]
    scale = max(1.0, float(np.max(np.abs(velocity))))
    return np.asarray(joint_position, dtype=np.float64) + HOLD_FRACTION * velocity / scale


def main(argv: Optional[Sequence[str]] = None, factory: Optional[RobotFactory] = None) -> int:
    """Parse the replay command, select the stack, and always write the trace."""
    args = _parse_args(argv)
    robot = None
    try:
        actions = read_actions(Path(args.steps))
        if args.max_steps is not None:
            actions = actions[: args.max_steps]
        robot = (factory or _build_robot)(args.stack, args)
        return _run(robot, actions, args)
    except KeyboardInterrupt:
        print("interrupted", flush=True)
        return 130
    except Exception as exc:  # setup failures should not print a traceback
        print(f"replay failed: {type(exc).__name__}: {exc}", flush=True)
        return 1
    finally:
        if robot is not None:
            robot.close()


def _build_robot(stack: str, args: argparse.Namespace) -> RobotPort:
    if stack == "official":
        import os

        from .official import OfficialRobot

        if not os.environ.get("DROID_CAMERA_BRIDGE_URL"):
            os.environ["DROID_CAMERA_BRIDGE_URL"] = args.bridge_url.rstrip("/") + "/frame"
        return OfficialRobot()
    from .neodroid import NeodroidRobot

    return NeodroidRobot(args.robot_host, args.robot_port, 15.0)


def _run(robot: RobotPort, actions: Sequence[ReplayAction], args: argparse.Namespace) -> int:
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir = new_run_dir(Path(args.out), "replay-" + args.stack, stamp)
    result = run_replay(robot, actions, pace=args.pace, hold_ms=args.hold_ms, track_target=args.track_target)
    write_steps_csv(run_dir, result.steps, filename="replay_steps.csv")
    payload: Dict[str, object] = {
        "stack": args.stack,
        "source": str(args.steps),
        "n_steps": len(result.steps),
        "duration_s": result.duration_s,
        "error": result.error,
        "pace": result.pace,
        "hold_ms": args.hold_ms,
        "track_target": args.track_target,
    }
    if result.pace == "source":
        holds = result.source_holds_ms or ()
        payload["source_holds_ms"] = {"min": min(holds), "median": median(holds), "max": max(holds)} if holds else None
        payload["source_holds_clipped"] = result.source_holds_clipped
    (run_dir / "replay.json").write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    print(f"replayed {len(result.steps)} steps on {args.stack} at {result.pace} pace; wrote {run_dir}")
    if result.error is not None:
        print(f"replay stopped early: {result.error}", flush=True)
    return 0 if result.error is None else 1


def _parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="replay logged actions on a robot stack")
    parser.add_argument("--stack", required=True, choices=("official", "neodroid"))
    parser.add_argument("--steps", required=True, help="source steps.csv")
    parser.add_argument("--out", default="runs")
    parser.add_argument("--robot-host", default="10.42.0.1")
    parser.add_argument("--robot-port", type=int, default=9090)
    parser.add_argument("--bridge-url", default="http://10.42.0.1:8765")
    parser.add_argument("--max-steps", type=int, default=None)
    parser.add_argument("--pace", choices=("source", "fixed"), default="source")
    parser.add_argument("--hold-ms", type=float, default=DEFAULT_HOLD_MS, help="hold for --pace fixed")
    parser.add_argument("--track-target", action="store_true", help="replay absolute targets, not the relative law")
    return parser.parse_args(argv)


if __name__ == "__main__":
    raise SystemExit(main())
