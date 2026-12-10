"""Shared types and ports for the two robot adapters.

These types are deliberately small and Python 3.7/3.8-compatible: the
official DROID ``robot`` environment runs on Python 3.7, and shared modules are
loaded there too.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from math import nan
from typing import Any, Dict, List, Mapping, Optional, Tuple

try:
    from typing import Protocol
except ImportError:  # Python 3.7, the official DROID client env
    from typing_extensions import Protocol

import numpy as np

JOINT_COUNT = 7
#: The chunk-execution control schemes: receding horizon and real-time chunking.
LOOPS = ("rh", "rtc")


def validate_loop(loop: str) -> str:
    """Return ``loop`` when it names a control scheme; raise ``ValueError`` otherwise."""
    if loop not in LOOPS:
        raise ValueError(f"loop must be one of {LOOPS}, got {loop!r}")
    return loop


class RobotPort(Protocol):
    """The narrow robot surface the shared runner needs.

    ``reset`` establishes the episode pose; ``observe`` supplies the
    observation for the start of a cycle; ``step`` only sends the action (the
    runner paces the cycle, not the adapter).
    """

    def reset(self) -> RobotObservation: ...

    def observe(self) -> RobotObservation: ...

    def step(self, action: np.ndarray) -> None: ...

    def drain_warnings(self) -> List[str]: ...

    def details(self) -> Dict[str, str]: ...

    def close(self) -> None: ...


class PolicyPort(Protocol):
    """A policy that maps one request dict to one response dict."""

    def infer(self, request: Mapping[str, Any]) -> Any: ...

    def metadata(self) -> Mapping[str, Any]: ...


class ChunkExecutorPort(Protocol):
    """The chunk executor the runner drives: one action per cycle, then cleanup."""

    def act(self, request: Mapping[str, Any]) -> Tuple[np.ndarray, Optional[float]]: ...

    def close(self) -> None: ...


@dataclass(frozen=True)
class RobotObservation:
    """A stack-independent observation: two RGB images plus proprioception.

    ``joint_velocity`` and ``joint_target`` are optional because the official
    stack has neither; adapters that have station ground truth fill them.
    """

    wrist_image: np.ndarray
    exterior_image: np.ndarray
    joint_position: np.ndarray
    gripper_position: float
    joint_velocity: Optional[np.ndarray] = None
    joint_target: Optional[np.ndarray] = None

    def __post_init__(self) -> None:
        joint = np.asarray(self.joint_position)
        if joint.shape != (JOINT_COUNT,):
            raise ValueError(f"joint_position must have shape ({JOINT_COUNT},), got {joint.shape}")
        if not isinstance(self.gripper_position, float):
            object.__setattr__(self, "gripper_position", float(self.gripper_position))
        for name, image in (("wrist_image", self.wrist_image), ("exterior_image", self.exterior_image)):
            array = np.asarray(image)
            if array.ndim != 3 or array.shape[2] < 3:
                raise ValueError(f"{name} must be (height, width, channels>=3), got {array.shape}")
        for name in ("joint_velocity", "joint_target"):
            value = getattr(self, name)
            if value is not None and np.asarray(value).shape != (JOINT_COUNT,):
                raise ValueError(f"{name} must have shape ({JOINT_COUNT},) or be None, got {np.asarray(value).shape}")


@dataclass(frozen=True)
class EpisodeConfig:
    """One rollout's prompt, loop limits, control scheme, and command rate.

    ``open_loop_horizon`` is the number of actions executed per returned chunk
    (the CLI's ``--execute-steps``); the full chunk is kept for RTC and
    ensembling. ``loop`` names the control scheme and ``ensembling`` enables the
    exponentially age-weighted temporal blend.
    """

    prompt: str
    max_steps: int = 600
    open_loop_horizon: int = 8
    #: Command rate in hertz; the runner's period is ``1 / control_hz``.
    control_hz: float = 15.0
    loop: str = "rh"
    ensembling: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.prompt, str) or not self.prompt.strip():
            raise ValueError("prompt must be a non-empty string")
        if self.max_steps < 1:
            raise ValueError("max_steps must be positive")
        if self.open_loop_horizon < 1:
            raise ValueError("open_loop_horizon (execute steps) must be positive")
        if (
            isinstance(self.control_hz, bool)
            or not isinstance(self.control_hz, (int, float))
            or not math.isfinite(float(self.control_hz))
            or float(self.control_hz) <= 0.0
        ):
            raise ValueError("control_hz must be a finite positive number")
        validate_loop(self.loop)
        if not isinstance(self.ensembling, bool):
            raise ValueError("ensembling must be a bool")


@dataclass(frozen=True)
class StepRecord:
    """One executed station step, before the next observation was used.

    ``t_wall_s`` is the cycle start (observation time), ``t_apply_s`` the
    command send time, both monotonic since episode start. ``hold_prev_ms`` is
    the measured interval since the previous command (``-1`` on the first
    row). ``step_ms`` is the ``robot.step`` call duration only. ``joint_target``
    is the measured target held during the command, backfilled from the next
    observation when the stack provides it; otherwise reconstructed; the last
    row is always reconstructed. The new fields have defaults so older
    constructors keep working.
    """

    step: int
    t_wall_s: float
    inferred: bool
    policy_infer_ms: float
    step_ms: float
    action: Tuple[float, ...]
    joint_position: Tuple[float, ...]
    gripper_position: float
    warnings: Tuple[str, ...]
    t_apply_s: float = nan
    hold_prev_ms: float = -1.0
    joint_velocity: Tuple[float, ...] = ()
    joint_target: Tuple[float, ...] = ()


@dataclass(frozen=True)
class EpisodeResult:
    """The result of one rollout; expected failures are a value, not an exception."""

    steps: Tuple[StepRecord, ...]
    duration_s: float
    error: Optional[str]
