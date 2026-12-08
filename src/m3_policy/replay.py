"""Replay a logged action sequence on either robot stack, without a policy.

The point is an A/B diagnostic for the hover behaviour: take a ``steps.csv``
from one stack, reset the other stack to the DROID pose, replay the logged
actions exactly, and compare the realized joint traces.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import json
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Callable, Optional, Sequence, Tuple

import numpy as np

from .manifest import new_run_dir, write_steps_csv
from .types import RobotObservation, RobotPort, StepRecord

CONTROL_HZ = 15.0
ACTION_COLUMNS = tuple(f"action_{index}" for index in range(8))
REQUIRED_COLUMNS = ("step",) + ACTION_COLUMNS


@dataclass(frozen=True)
class ReplayAction:
    """One row of a logged action sequence."""

    step: int
    action: Tuple[float, ...]


@dataclass(frozen=True)
class ReplayResult:
    """The partial or complete replay trace; expected failures are values."""

    steps: Tuple[StepRecord, ...]
    duration_s: float
    error: Optional[str]


RobotFactory = Callable[[str, argparse.Namespace], RobotPort]


def read_actions(path: Path) -> Tuple[ReplayAction, ...]:
    """Read ``step`` and ``action_0..7`` in file order; values are not altered."""
    with Path(path).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        missing = [column for column in REQUIRED_COLUMNS if column not in (reader.fieldnames or ())]
        if missing:
            raise ValueError(f"steps CSV is missing columns: {', '.join(missing)}")
        actions = []
        for row in reader:
            values = tuple(float(row[column]) for column in ACTION_COLUMNS)
            if not all(np.isfinite(value) for value in values):
                raise ValueError("steps CSV contains a non-finite action")
            actions.append(ReplayAction(step=int(row["step"]), action=values))
    return tuple(actions)


def run_replay(
    robot: RobotPort,
    actions: Sequence[ReplayAction],
    clock: Callable[[], float] = time.monotonic,
) -> ReplayResult:
    """Reset once, then replay every action in order; keep a partial trace on failure."""
    started = clock()
    records = []
    error = None
    try:
        observation = robot.reset()
        for item in actions:
            cycle_started = clock()
            record = _pre_action_record(item, observation, started, cycle_started)
            records.append(record)
            step_started = clock()
            observation = robot.step(np.asarray(item.action, dtype=np.float64), cycle_started)
            records[-1] = replace(
                record,
                step_ms=(clock() - step_started) * 1000.0,
                warnings=tuple(robot.drain_warnings()),
            )
    except KeyboardInterrupt:
        raise
    except Exception as exc:  # expected station failures become a result value
        error = f"{type(exc).__name__}: {exc}"
    return ReplayResult(steps=tuple(records), duration_s=clock() - started, error=error)


def _pre_action_record(
    item: ReplayAction,
    observation: RobotObservation,
    started: float,
    cycle_started: float,
) -> StepRecord:
    # steps.csv stores the observation before the action, so replay must too.
    return StepRecord(
        step=item.step,
        t_wall_s=cycle_started - started,
        inferred=False,
        policy_infer_ms=0.0,
        step_ms=0.0,
        action=item.action,
        joint_position=tuple(float(value) for value in observation.joint_position),
        gripper_position=float(observation.gripper_position),
        warnings=(),
    )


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

    return NeodroidRobot(args.robot_host, args.robot_port, CONTROL_HZ)


def _run(robot: RobotPort, actions: Sequence[ReplayAction], args: argparse.Namespace) -> int:
    run_dir = new_run_dir(Path(args.out), "replay-" + args.stack, _timestamp())
    result = run_replay(robot, actions)
    write_steps_csv(run_dir, result.steps, filename="replay_steps.csv")
    payload = {
        "stack": args.stack,
        "source": str(args.steps),
        "n_steps": len(result.steps),
        "duration_s": result.duration_s,
        "error": result.error,
    }
    (run_dir / "replay.json").write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    print(
        f"replayed {len(result.steps)} steps on {args.stack}; wrote {run_dir / 'replay_steps.csv'}",
        flush=True,
    )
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
    return parser.parse_args(argv)


def _timestamp() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")


if __name__ == "__main__":
    raise SystemExit(main())
