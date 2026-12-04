"""DROID action postprocessing: binarize the gripper, clip, and send."""

from __future__ import annotations

from typing import Any

import numpy as np

ACTION_SIZE = 8
GRIPPER_INDEX = 7
GRIPPER_THRESHOLD = 0.5


class ActionError(ValueError):
    """A policy action chunk cannot be turned into a station action."""


def postprocess_action(action: object) -> np.ndarray:
    """Binarize the gripper ``> 0.5``, clip to [-1, 1], and return an ``(8,)`` copy."""
    vector = _as_action(action)
    vector[GRIPPER_INDEX] = 1.0 if vector[GRIPPER_INDEX] > GRIPPER_THRESHOLD else 0.0
    return np.clip(vector, -1.0, 1.0)


def _as_action(action: Any) -> np.ndarray:
    try:
        vector = np.array(action, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ActionError(f"action must be numeric: {exc}") from exc
    if vector.shape != (ACTION_SIZE,):
        raise ActionError(f"action must have shape ({ACTION_SIZE},), got {vector.shape}")
    if not bool(np.isfinite(vector).all()):
        raise ActionError("action contains a non-finite value")
    return vector
