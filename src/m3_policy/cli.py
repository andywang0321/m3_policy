"""The CLI composition root: the only module that builds real robots, policies and writers."""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from threepio import Robot
from threepio.exceptions import ThreepioError

from .policy import FakePolicy, OpenpiPolicy, PolicyPort, PolicyUnavailable
from .records import STACK_LABEL, EpisodeRecord, HumanVerdict, TrialSpec, make_record, record_to_dict, summarize
from .report import print_record, print_summary
from .runner import ABORT_INTERRUPTED, EpisodeConfig, EpisodeResult, RobotPort, run_episode
from .video import FrameRecorder, FrameRecordingRobot

DEFAULT_ROBOT_HOST = "127.0.0.1"
DEFAULT_POLICY_HOST = "10.42.0.2"
DEFAULT_ROBOT_PORT = 50051
DEFAULT_POLICY_PORT = 8000
DEFAULT_MAX_STEPS = 600
DEFAULT_OPEN_LOOP_HORIZON = 8
DEFAULT_TRIALS = 10


@dataclass(frozen=True)
class RunConfig:
    prompt: str
    trials: int = DEFAULT_TRIALS
    robot_host: str = DEFAULT_ROBOT_HOST
    robot_port: int = DEFAULT_ROBOT_PORT
    policy_host: str = DEFAULT_POLICY_HOST
    policy_port: int = DEFAULT_POLICY_PORT
    max_steps: int = DEFAULT_MAX_STEPS
    open_loop_horizon: int = DEFAULT_OPEN_LOOP_HORIZON
    out: Path = Path("runs/neodroid")
    video_dir: Path | None = None
    fake_policy: bool = False
    yes: bool = False

    def __post_init__(self) -> None:
        if not self.prompt:
            raise ValueError("prompt must be a non-empty string")
        if self.trials < 1 or self.max_steps < 1 or self.open_loop_horizon < 1:
            raise ValueError("trials, max_steps and open_loop_horizon must be positive")


@dataclass(frozen=True)
class CliDeps:
    robot_factory: Callable[[str, int], RobotPort]
    policy_factory: Callable[[RunConfig], PolicyPort]
    input_fn: Callable[[str], str]
    print_fn: Callable[[str], None]
    clock: Callable[[], float]
    monotonic: Callable[[], float]
    now: Callable[[], datetime]


@dataclass
class _Session:
    config: RunConfig
    deps: CliDeps
    robot: RobotPort
    policy: PolicyPort
    station_rate_hz: float | None
    log_path: Path


def main(argv: Sequence[str] | None = None, deps: CliDeps | None = None) -> int:
    """Run the CLI; ``deps`` is the injection seam for offline end-to-end tests."""
    arguments = sys.argv[1:] if argv is None else list(argv)
    config = parse_args(arguments)
    return run_session(config, deps if deps is not None else default_deps())


def parse_args(argv: Sequence[str]) -> RunConfig:
    namespace = _build_parser().parse_args(list(argv))
    return RunConfig(
        prompt=namespace.prompt,
        trials=namespace.trials,
        robot_host=namespace.robot_host,
        robot_port=namespace.robot_port,
        policy_host=namespace.policy_host,
        policy_port=namespace.policy_port,
        max_steps=namespace.max_steps,
        open_loop_horizon=namespace.open_loop_horizon,
        out=Path(namespace.out),
        video_dir=Path(namespace.video_dir) if namespace.video_dir else None,
        fake_policy=namespace.fake_policy,
        yes=namespace.yes,
    )


def run_session(config: RunConfig, deps: CliDeps) -> int:
    """Confirm, connect, run every trial, and write ``episodes.jsonl`` + ``summary.json``."""
    if not _confirm(config, deps):
        deps.print_fn("Not confirmed; nothing was run.")
        return 1
    out = config.out
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / "episodes.jsonl"
    log_path.write_text("", encoding="utf-8")
    try:
        with deps.robot_factory(config.robot_host, config.robot_port) as robot:
            policy = deps.policy_factory(config)
            session = _Session(config, deps, robot, policy, _station_rate(robot), log_path)
            records = _run_trials(session)
    except PolicyUnavailable as exc:
        deps.print_fn(f"policy unavailable: {exc}")
        return 2
    except (OSError, ThreepioError) as exc:
        deps.print_fn(f"station unavailable at {config.robot_host}:{config.robot_port}: {exc}")
        return 2
    summary = summarize(records)
    summary.update({"prompt": config.prompt, "generated_at": deps.now().isoformat(timespec="seconds")})
    summary_path = out / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print_summary(deps.print_fn, summary)
    deps.print_fn(f"wrote {log_path} and {summary_path}")
    return 0


def default_deps() -> CliDeps:
    return CliDeps(
        robot_factory=_connect_robot,
        policy_factory=_default_policy,
        input_fn=input,
        print_fn=print,
        clock=time.perf_counter,
        monotonic=time.monotonic,
        now=datetime.now,
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m m3_policy", description="Run π0.5-DROID trials on neodroid.")
    parser.add_argument("--prompt", required=True, help="task instruction sent to the policy")
    parser.add_argument("--trials", type=_positive_int, default=DEFAULT_TRIALS)
    parser.add_argument("--robot-host", default=DEFAULT_ROBOT_HOST)
    parser.add_argument("--robot-port", type=_positive_int, default=DEFAULT_ROBOT_PORT)
    parser.add_argument("--policy-host", default=DEFAULT_POLICY_HOST)
    parser.add_argument("--policy-port", type=_positive_int, default=DEFAULT_POLICY_PORT)
    parser.add_argument("--max-steps", type=_positive_int, default=DEFAULT_MAX_STEPS)
    parser.add_argument("--open-loop-horizon", type=_positive_int, default=DEFAULT_OPEN_LOOP_HORIZON)
    parser.add_argument("--out", default="runs/neodroid", help="directory for episodes.jsonl and summary.json")
    parser.add_argument("--video-dir", default=None, help="optional directory for review JPEG frames")
    parser.add_argument("--fake-policy", action="store_true", help="use deterministic zero chunks")
    parser.add_argument("--yes", action="store_true", help="skip the safety confirmation")
    return parser


def _positive_int(value: str) -> int:
    try:
        number = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected an integer, got {value!r}") from exc
    if number < 1:
        raise argparse.ArgumentTypeError(f"expected a positive integer, got {number}")
    return number


def _connect_robot(host: str, port: int) -> RobotPort:
    return Robot(host=host, port=port)


def _default_policy(config: RunConfig) -> PolicyPort:
    if config.fake_policy:
        return FakePolicy()
    return OpenpiPolicy(host=config.policy_host, port=config.policy_port)


def _confirm(config: RunConfig, deps: CliDeps) -> bool:
    if config.yes:
        return True
    deps.print_fn(f"Connecting to the neodroid station at {config.robot_host}:{config.robot_port} moves a Franka arm.")
    deps.print_fn("Only continue if the workspace is clear, the arm is in the DROID pose, and the e-stop is in reach.")
    try:
        answer = deps.input_fn("Type 'yes' to continue: ").strip().lower()
    except EOFError:
        return False
    return answer == "yes"


def _station_rate(robot: RobotPort) -> float | None:
    try:
        spec = robot.spec()
    except (OSError, ThreepioError):
        return None
    value = spec.get("achieved_rate_hz")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _run_trials(session: _Session) -> list[EpisodeRecord]:
    records: list[EpisodeRecord] = []
    for trial in range(1, session.config.trials + 1):
        record, stop = _run_trial(session, trial)
        if record is not None:
            _append_record(session.log_path, record)
            records.append(record)
        if stop:
            break
    return records


def _run_trial(session: _Session, trial: int) -> tuple[EpisodeRecord | None, bool]:
    config = session.config
    session.deps.print_fn(f"Trial {trial}/{config.trials} | stack={STACK_LABEL} | prompt={config.prompt!r}")
    try:
        if trial > 1 and not _wait_for_reset(session.deps):
            return None, True
        robot = _robot_with_video(session, trial)
        episode = EpisodeConfig(config.prompt, config.max_steps, config.open_loop_horizon)
        result = run_episode(robot, session.policy, episode, session.deps.clock)
        if result.abort_reason == ABORT_INTERRUPTED:
            session.deps.print_fn("Interrupted; stopping the session.")
        return _finalize(session, trial, result), result.aborted
    except KeyboardInterrupt:
        session.deps.print_fn("Interrupted; stopping the session.")
        return None, True


def _wait_for_reset(deps: CliDeps) -> bool:
    deps.print_fn("Reset the task object to the starting scene, then press Enter to start the trial.")
    try:
        deps.input_fn("> ")
    except EOFError:
        return False
    return True


def _robot_with_video(session: _Session, trial: int) -> RobotPort:
    if session.config.video_dir is None:
        return session.robot
    recorder = FrameRecorder(session.config.video_dir / f"trial_{trial:03d}", clock=session.deps.monotonic)
    return FrameRecordingRobot(session.robot, recorder)


def _finalize(session: _Session, trial: int, result: EpisodeResult) -> EpisodeRecord:
    verdict = _verdict(session.deps, result)
    video_path = None
    if session.config.video_dir is not None:
        video_path = str(session.config.video_dir / f"trial_{trial:03d}")
    spec = TrialSpec(trial, session.config.prompt, session.station_rate_hz, video_path)
    record = make_record(spec, verdict, result, session.deps.now().isoformat(timespec="seconds"))
    print_record(session.deps.print_fn, record)
    return record


def _verdict(deps: CliDeps, result: EpisodeResult) -> HumanVerdict:
    if result.aborted:
        return HumanVerdict(success=False, failure_reason=result.abort_reason)
    if _ask_yes_no(deps, "Did this trial succeed? [y/n] "):
        return HumanVerdict(success=True)
    try:
        reason = deps.input_fn("Failure reason (optional): ").strip()
    except EOFError:
        raise KeyboardInterrupt from None
    return HumanVerdict(success=False, failure_reason=reason or None)


def _ask_yes_no(deps: CliDeps, question: str) -> bool:
    while True:
        try:
            answer = deps.input_fn(question).strip().lower()
        except EOFError:
            raise KeyboardInterrupt from None
        if answer in ("y", "yes"):
            return True
        if answer in ("n", "no"):
            return False
        deps.print_fn("Please answer 'y' or 'n'.")


def _append_record(path: Path, record: EpisodeRecord) -> None:
    with path.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(record_to_dict(record), sort_keys=True) + "\n")
