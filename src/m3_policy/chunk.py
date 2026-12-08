"""Receding-horizon action chunk execution: infer, then execute ``horizon`` rows."""

from __future__ import annotations

import time
from typing import Any, Callable, Mapping, Optional, Tuple

import numpy as np

from .transforms import validate_chunk
from .types import PolicyPort

Clock = Callable[[], float]


class ActionChunkExecutor:
    """One action per call; infer a new chunk only when the current one is spent."""

    def __init__(self, policy: PolicyPort, horizon: int, clock: Clock = time.monotonic) -> None:
        if horizon < 1:
            raise ValueError("horizon must be positive")
        self._policy = policy
        self._horizon = horizon
        self._clock = clock
        self._chunk: Optional[np.ndarray] = None
        self._index = 0

    @property
    def horizon(self) -> int:
        return self._horizon

    def act(self, request: Mapping[str, Any]) -> Tuple[np.ndarray, Optional[float]]:
        """Return the next action and the inference time when a chunk was fetched."""
        infer_ms: Optional[float] = None
        if self._chunk is None or self._index >= self._horizon:
            started = self._clock()
            response = self._policy.infer(request)
            infer_ms = (self._clock() - started) * 1000.0
            self._chunk = validate_chunk(response, self._horizon)
            self._index = 0
        assert self._chunk is not None
        action = self._chunk[self._index].copy()
        self._index += 1
        return action, infer_ms
