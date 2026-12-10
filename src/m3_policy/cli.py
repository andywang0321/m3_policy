"""The shared command surface: parse args, build a run directory, run one episode."""

from __future__ import annotations

import argparse
import datetime
from pathlib import Path
from typing import Callable, Optional, Sequence

from .manifest import (
    RunSpec,
    build_manifest,
    new_run_dir,
    write_episode_result,
    write_run_manifest,
    write_steps_csv,
)
from .policy import OpenpiPolicy
from .runner import run_episode
from .types import LOOPS, EpisodeConfig, RobotPort
from .versions import version_report

DEFAULT_POLICY_HOST = "127.0.0.1"
DEFAULT_POLICY_PORT = 8000
DEFAULT_ROBOT_HOST = "10.42.0.1"
DEFAULT_ROBOT_PORT = 9090
DEFAULT_RATE_HZ = 15.0
DEFAULT_MAX_STEPS = 600
DEFAULT_EXECUTE_STEPS = 8
DEFAULT_LOOP = "rh"
DEFAULT_OUT = "runs"

AdapterFactory = Callable[[argparse.Namespace], RobotPort]


def add_common_args(parser: argparse.ArgumentParser) -> None:
    """Add the flags both stack-specific entry points accept."""
    parser.add_argument("--prompt", required=True, help="language instruction for this episode")
    parser.add_argument("--policy-host", default=DEFAULT_POLICY_HOST)
    parser.add_argument("--policy-port", type=int, default=DEFAULT_POLICY_PORT)
    parser.add_argument("--robot-host", default=DEFAULT_ROBOT_HOST)
    parser.add_argument("--robot-port", type=int, default=DEFAULT_ROBOT_PORT)
    parser.add_argument(
        "--rate",
        "--robot-rate",
        dest="rate",
        type=float,
        default=DEFAULT_RATE_HZ,
        help="control rate in Hz; the command period is 1/rate (default 15 Hz = 66.7 ms)",
    )
    parser.add_argument("--max-steps", type=int, default=DEFAULT_MAX_STEPS)
    _add_chunk_args(parser)
    parser.add_argument("--bridge-url", default="http://10.42.0.1:8765")
    parser.add_argument("--out", default=DEFAULT_OUT, help="directory for run.json and steps.csv")


def _add_chunk_args(parser: argparse.ArgumentParser) -> None:
    """Add the chunk-execution scheme flags shared by every stack."""
    parser.add_argument(
        "--execute-steps",
        "--open-loop-horizon",
        dest="execute_steps",
        type=int,
        default=DEFAULT_EXECUTE_STEPS,
        help="actions executed from each returned chunk before re-inferring (default 8)",
    )
    parser.add_argument(
        "--loop",
        choices=LOOPS,
        default=DEFAULT_LOOP,
        help="chunk-execution control scheme: 'rh' receding horizon or 'rtc' real-time chunking",
    )
    parser.add_argument(
        "--ensembling",
        action="store_true",
        help="blend overlapping predictions of consecutive chunks with exponential age weights",
    )


def parse_args(description: str, argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    """Parse the common arguments for one stack entry point."""
    parser = argparse.ArgumentParser(description=description)
    add_common_args(parser)
    return parser.parse_args(argv)


def run(robot: RobotPort, policy: OpenpiPolicy, args: argparse.Namespace, stack: str) -> int:
    """Execute one episode, write the run directory, and print a summary."""
    started_at = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")
    run_dir = new_run_dir(Path(args.out), stack, _timestamp())
    manifest = build_manifest(
        RunSpec(
            stack,
            args.prompt,
            args.execute_steps,
            args.max_steps,
            started_at,
            args.rate,
            loop=args.loop,
            ensembling=args.ensembling,
        ),
        policy.metadata(),
        robot.details(),
        version_report(Path(__file__).resolve().parents[2]),
    )
    write_run_manifest(run_dir, manifest)
    result = run_episode(robot, policy, _episode_config(args))
    write_steps_csv(run_dir, result.steps)
    write_episode_result(run_dir, result)
    _print_summary(stack, run_dir, len(result.steps), result.error, result.duration_s, args.rate)
    return 0 if result.error is None else 1


def _episode_config(args: argparse.Namespace) -> EpisodeConfig:
    """Build the runner config from the parsed flags; one source of truth."""
    return EpisodeConfig(
        args.prompt,
        args.max_steps,
        args.execute_steps,
        control_hz=args.rate,
        loop=args.loop,
        ensembling=args.ensembling,
    )


def main(adapter_factory: AdapterFactory, stack: str, argv: Optional[Sequence[str]] = None) -> int:
    """Compose one stack's robot, connect the policy, run, and always close the robot."""
    args = parse_args(f"m3_policy {stack} rollout", argv)
    robot: Optional[RobotPort] = None
    try:
        robot = adapter_factory(args)
        policy = OpenpiPolicy(args.policy_host, args.policy_port)
        return run(robot, policy, args, stack)
    except KeyboardInterrupt:
        print("interrupted", flush=True)
        return 130
    except Exception as exc:  # expected setup failures should not print a traceback
        print(f"{stack} rollout failed: {type(exc).__name__}: {exc}", flush=True)
        return 1
    finally:
        if robot is not None:
            robot.close()


def _timestamp() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def _print_summary(stack: str, run_dir: Path, steps: int, error: Optional[str], duration_s: float, rate: float) -> None:
    period_ms = 1000.0 / rate
    print(f"{stack}: {steps} steps in {duration_s:.1f} s at {rate:g} Hz ({period_ms:.1f} ms per command)", flush=True)
    if error is not None:
        print(f"{stack}: stopped early: {error}", flush=True)
    print(f"wrote {run_dir / 'run.json'}", flush=True)
    print(f"wrote {run_dir / 'steps.csv'}", flush=True)
