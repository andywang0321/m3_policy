"""The one observation/action transform shared by both robot adapters."""

from __future__ import annotations

from typing import Any, Dict, Mapping

import numpy as np
from openpi_client import image_tools

from .types import RobotObservation

POLICY_IMAGE_SIZE = 224
ACTION_SIZE = 8
JOINT_COUNT = 7


def to_uint8_hwc(image: np.ndarray) -> np.ndarray:
    """Return an ``(H, W, 3)`` uint8 RGB image."""
    array = np.asarray(image)
    if np.issubdtype(array.dtype, np.floating):
        array = (255.0 * array).astype(np.uint8)
    if array.ndim != 3 or array.shape[2] < 3:
        raise ValueError(f"image must be (H, W, channels>=3), got {array.shape}")
    return np.ascontiguousarray(array[..., :3], dtype=np.uint8)


def build_policy_request(observation: RobotObservation, prompt: str) -> Dict[str, Any]:
    """Build the openpi DROID request from one stack-independent observation."""
    if not isinstance(prompt, str) or not prompt.strip():
        raise ValueError("prompt must be a non-empty string")
    return {
        "observation/exterior_image_1_left": image_tools.resize_with_pad(
            to_uint8_hwc(observation.exterior_image), POLICY_IMAGE_SIZE, POLICY_IMAGE_SIZE
        ),
        "observation/wrist_image_left": image_tools.resize_with_pad(
            to_uint8_hwc(observation.wrist_image), POLICY_IMAGE_SIZE, POLICY_IMAGE_SIZE
        ),
        "observation/joint_position": np.asarray(observation.joint_position, dtype=np.float32).reshape(JOINT_COUNT),
        "observation/gripper_position": np.asarray([observation.gripper_position], dtype=np.float32),
        "prompt": prompt,
    }


def validate_chunk(response: Any, horizon: int, full: bool = False) -> np.ndarray:
    """Extract the actions from a policy response.

    pi05-DROID returns a ``(15, 8)`` chunk and older pi0 examples return
    ``(10, 8)``; neither length is asserted. Any chunk with at least ``horizon``
    rows and at least 8 columns is accepted. By default the first ``horizon``
    rows are returned; ``full=True`` keeps the whole chunk so the control loop
    can use the overlap between consecutive chunks.
    """
    raw = response["actions"] if isinstance(response, Mapping) else response
    chunk = np.asarray(raw, dtype=np.float32)
    if chunk.ndim != 2:
        raise ValueError(f"action chunk must be 2-D, got shape {chunk.shape}")
    if chunk.shape[1] < ACTION_SIZE:
        raise ValueError(f"action chunk must have >= {ACTION_SIZE} columns, got {chunk.shape[1]}")
    if chunk.shape[0] < horizon:
        raise ValueError(f"action chunk has {chunk.shape[0]} rows, fewer than horizon {horizon}")
    if not bool(np.isfinite(chunk).all()):
        raise ValueError("action chunk contains a non-finite number")
    rows = chunk.shape[0] if full else horizon
    return chunk[:rows, :ACTION_SIZE].copy()


def postprocess_action(row: np.ndarray) -> np.ndarray:
    """Binarize gripper > 0.5 and clip the 8-vector to ``[-1, 1]``."""
    action = np.asarray(row, dtype=np.float32).reshape(-1)
    if action.shape != (ACTION_SIZE,):
        raise ValueError(f"action must have shape ({ACTION_SIZE},), got {action.shape}")
    if not bool(np.isfinite(action).all()):
        raise ValueError("action contains a non-finite number")
    action = action.copy()
    action[-1] = 1.0 if action[-1] > 0.5 else 0.0
    return np.clip(action, -1.0, 1.0)
