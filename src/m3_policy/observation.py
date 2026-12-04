"""Turn a station observation into a π0.5-DROID policy request.

The station sends RGB8 images; openpi's ``resize_with_pad`` is replicated here
with Pillow so the runner does not import openpi. Channels are never flipped.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import numpy as np
from PIL import Image
from threepio.droid import to_openpi
from threepio.exceptions import ThreepioError

POLICY_IMAGE_SIZE = 224
IMAGE_CHANNELS = 3
IMAGE_KEYS = (
    "observation/exterior_image_1_left",
    "observation/wrist_image_left",
)


class ObservationError(ValueError):
    """The station observation cannot be turned into a policy request."""


def resize_with_pad(image: np.ndarray, height: int, width: int) -> np.ndarray:
    """Resize an RGB uint8 image to ``height`` x ``width`` with zero padding."""
    array = _as_rgb_image(image)
    if height < 1 or width < 1:
        raise ObservationError("target image dimensions must be positive")
    if array.shape[:2] == (height, width):
        return array.copy()
    ratio = max(array.shape[1] / width, array.shape[0] / height)
    resized = Image.fromarray(array).resize(
        (max(1, int(array.shape[1] / ratio)), max(1, int(array.shape[0] / ratio))),
        resample=Image.Resampling.BILINEAR,
    )
    canvas = Image.new("RGB", (width, height), 0)
    offset = ((width - resized.width) // 2, (height - resized.height) // 2)
    canvas.paste(resized, offset)
    return np.asarray(canvas, dtype=np.uint8)


def build_policy_request(obs: Mapping[str, Any], prompt: str) -> dict[str, Any]:
    """Build the exact dict the π0.5-DROID server consumes from a station observation."""
    try:
        request = to_openpi(obs, prompt)
    except ThreepioError as exc:
        raise ObservationError(str(exc)) from exc
    for key in IMAGE_KEYS:
        request[key] = resize_with_pad(obs[key], POLICY_IMAGE_SIZE, POLICY_IMAGE_SIZE)
    return request


def _as_rgb_image(image: Any) -> np.ndarray:
    if not isinstance(image, np.ndarray):
        raise ObservationError("observation images must be numpy arrays")
    if image.ndim != 3 or image.shape[2] != IMAGE_CHANNELS:
        raise ObservationError(f"observation images must be (H, W, {IMAGE_CHANNELS}), got {image.shape}")
    if image.dtype != np.uint8:
        raise ObservationError(f"observation images must be uint8, got {image.dtype}")
    return image
