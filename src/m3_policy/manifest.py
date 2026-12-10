"""Run manifests and per-step CSV logging."""

from __future__ import annotations

import csv
import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence, Tuple

from .types import EpisodeResult, StepRecord

ACTION_SIZE = 8
JOINT_COUNT = 7
# Old columns keep their order; instrumentation is appended after ``warnings``.
# ``step_ms`` is the ``robot.step`` call duration only; the runner owns pacing.
CSV_HEADER = (
    ["step", "t_wall_s", "inferred", "policy_infer_ms", "step_ms"]
    + [f"action_{index}" for index in range(ACTION_SIZE)]
    + [f"joint_{index}" for index in range(JOINT_COUNT)]
    + ["gripper_position", "warnings"]
    + ["t_apply_s", "hold_prev_ms"]
    + [f"joint_velocity_{index}" for index in range(JOINT_COUNT)]
    + [f"joint_target_{index}" for index in range(JOINT_COUNT)]
)


@dataclass(frozen=True)
class RunSpec:
    """The stack, prompt, loop limits, control scheme, and start time for one run."""

    stack: str
    prompt: str
    open_loop_horizon: int
    max_steps: int
    started_at: str
    control_hz: float = 15.0
    loop: str = "rh"
    ensembling: bool = False


@dataclass(frozen=True)
class RunManifest:
    """Everything needed to reproduce one rollout's software and inputs."""

    stack: str
    prompt: str
    open_loop_horizon: int
    max_steps: int
    started_at: str
    control_hz: float
    loop: str
    ensembling: bool
    execute_steps: int
    policy: Mapping[str, Any]
    robot: Mapping[str, str]
    versions: Mapping[str, str]


def build_manifest(
    spec: RunSpec,
    policy_metadata: Mapping[str, Any],
    robot_details: Mapping[str, str],
    versions: Mapping[str, str],
) -> RunManifest:
    """Assemble the manifest for one run directory."""
    return RunManifest(
        stack=spec.stack,
        prompt=spec.prompt,
        open_loop_horizon=spec.open_loop_horizon,
        execute_steps=spec.open_loop_horizon,
        max_steps=spec.max_steps,
        started_at=spec.started_at,
        control_hz=spec.control_hz,
        loop=spec.loop,
        ensembling=spec.ensembling,
        policy=policy_metadata,
        robot=robot_details,
        versions=versions,
    )


def write_run_manifest(run_dir: Path, manifest: RunManifest) -> Path:
    """Write ``run.json``; policy metadata is serialised with ``default=str``."""
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / "run.json"
    path.write_text(json.dumps(asdict(manifest), indent=2, sort_keys=True, default=str), encoding="utf-8")
    return path


def write_steps_csv(run_dir: Path, steps: Sequence[StepRecord], filename: str = "steps.csv") -> Path:
    """Write one row per station step to a CSV with the shared column layout."""
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / filename
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(CSV_HEADER)
        for step in steps:
            writer.writerow(_step_row(step))
    return path


def write_episode_result(run_dir: Path, result: EpisodeResult) -> Path:
    """Write ``result.json`` so a failed rollout is still inspectable."""
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / "result.json"
    payload = {
        "n_steps": len(result.steps),
        "duration_s": result.duration_s,
        "error": result.error,
    }
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    return path


def new_run_dir(root: Path, stack: str, timestamp: str) -> Path:
    """Create ``<root>/<stack>-<timestamp>``."""
    path = Path(os.fspath(root)) / f"{stack}-{timestamp}"
    path.mkdir(parents=True, exist_ok=True)
    return path


def _step_row(step: StepRecord) -> list:
    row = [
        step.step,
        f"{step.t_wall_s:.6f}",
        int(step.inferred),
        f"{step.policy_infer_ms:.3f}",
        f"{step.step_ms:.3f}",
    ]
    row.extend(f"{value:.6f}" for value in step.action)
    row.extend(f"{value:.6f}" for value in step.joint_position)
    row.append(f"{step.gripper_position:.6f}")
    row.append("|".join(step.warnings))
    row.append(f"{step.t_apply_s:.6f}")
    row.append(f"{step.hold_prev_ms:.6f}")
    row.extend(_vector_values(step.joint_velocity))
    row.extend(_vector_values(step.joint_target))
    return row


def _vector_values(values: Tuple[float, ...]) -> list:
    """Seven formatted values; missing entries are ``nan``."""
    return [f"{values[index]:.6f}" if index < len(values) else "nan" for index in range(JOINT_COUNT)]
