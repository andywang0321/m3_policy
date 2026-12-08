"""Shared types and ports for the two robot adapters.

These types are deliberately small and Python 3.7/3.8-compatible: the
official DROID ``robot`` environment runs on Python 3.7, and shared modules are
loaded there too.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Mapping, Optional, Tuple

try:
    from typing import Protocol
except ImportError:  # Python 3.7, the official DROID client env
    from typing_extensions import Protocol

import numpy as np

JOINT_COUNT = 7


class RobotPort(Protocol):
    """The narrow robot surface the shared runner needs."""

    def reset(self) -> RobotObservation: ...

    def step(self, action: np.ndarray, cycle_started_s: float) -> RobotObservation: ...

    def drain_warnings(self) -> List[str]: ...

    def details(self) -> Dict[str, str]: ...

    def close(self) -> None: ...


class PolicyPort(Protocol):
    """A policy that maps one request dict to one response dict."""

    def infer(self, request: Mapping[str, Any]) -> Any: ...

    def metadata(self) -> Mapping[str, Any]: ...


@dataclass(frozen=True)
class RobotObservation:
    """A stack-independent observation: two RGB images plus proprioception."""

    wrist_image: np.ndarray
    exterior_image: np.ndarray
    joint_position: np.ndarray
    gripper_position: float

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


@dataclass(frozen=True)
class EpisodeConfig:
    """One rollout's prompt and loop limits."""

    prompt: str
    max_steps: int = 600
    open_loop_horizon: int = 8

    def __post_init__(self) -> None:
        if not isinstance(self.prompt, str) or not self.prompt.strip():
            raise ValueError("prompt must be a non-empty string")
        if self.max_steps < 1:
            raise ValueError("max_steps must be positive")
        if self.open_loop_horizon < 1:
            raise ValueError("open_loop_horizon must be positive")


@dataclass(frozen=True)
class StepRecord:
    """One executed station step, before the next observation was used."""

    step: int
    t_wall_s: float
    inferred: bool
    policy_infer_ms: float
    step_ms: float
    action: Tuple[float, ...]
    joint_position: Tuple[float, ...]
    gripper_position: float
    warnings: Tuple[str, ...]


@dataclass(frozen=True)
class EpisodeResult:
    """The result of one rollout; expected failures are a value, not an exception."""

    steps: Tuple[StepRecord, ...]
    duration_s: float
    error: Optional[str]
