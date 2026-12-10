"""Selectable action-chunk execution: receding horizon (RH) or real-time chunking (RTC).

The default is exactly openpi's DROID loop: receding horizon, execute the first
``execute_steps`` rows of each returned chunk, no temporal ensembling. RTC
submits the next inference ``lead = min(2, max(1, execute_steps - 1))`` rows
before the execute horizon and keeps executing the current chunk while it runs;
the switch is aligned to the global step the request was launched from. Temporal
ensembling blends overlapping predictions with an exponential age weight,
``w_old = exp(-0.01 * age_steps)`` against ``w_new = 1``, normalised.

Python 3.7-compatible: this module also runs in the official DROID client.
"""

from __future__ import annotations

import time
from concurrent.futures import Future, ThreadPoolExecutor
from typing import Any, Callable, Mapping, Optional, Tuple

import numpy as np

from .transforms import validate_chunk
from .types import ChunkExecutorPort, PolicyPort, validate_loop

Clock = Callable[[], float]
#: Exponential decay of an older chunk's prediction per elapsed global step.
AGE_DECAY_PER_STEP = 0.01


def create_executor(
    policy: PolicyPort,
    execute_steps: int,
    loop: str = "rh",
    ensembling: bool = False,
    *,
    clock: Clock = time.monotonic,
) -> ChunkExecutorPort:
    """Build the chunk executor the runner drives for one episode."""
    validate_loop(loop)
    if loop == "rtc":
        return RtcChunkExecutor(policy, execute_steps, clock=clock, ensembling=ensembling)
    return ActionChunkExecutor(policy, execute_steps, clock=clock, ensembling=ensembling)


class ActionChunkExecutor:
    """Receding horizon: infer inline when the current chunk's execute window is spent."""

    def __init__(
        self, policy: PolicyPort, horizon: int, clock: Clock = time.monotonic, ensembling: bool = False
    ) -> None:
        if horizon < 1:
            raise ValueError("horizon (execute steps) must be positive")
        self._policy = policy
        self._horizon = horizon
        self._clock = clock
        self._ensembling = ensembling
        self._chunk: Optional[np.ndarray] = None
        self._start = 0
        self._index = 0
        self._step = 0
        self._prev_chunk: Optional[np.ndarray] = None
        self._prev_start = 0

    @property
    def horizon(self) -> int:
        return self._horizon

    def act(self, request: Mapping[str, Any]) -> Tuple[np.ndarray, Optional[float]]:
        """Return the next action and the inference time when a chunk was fetched."""
        step = self._step
        self._step += 1
        infer_ms: Optional[float] = None
        if self._chunk is None or self._index >= self._horizon:
            started = self._clock()
            response = self._policy.infer(request)
            infer_ms = (self._clock() - started) * 1000.0
            raw = validate_chunk(response, self._horizon, full=True)
            chunk = self._ensembled(raw, step)
            self._prev_chunk, self._prev_start = raw, step
            self._chunk, self._start, self._index = chunk, step, 0
        assert self._chunk is not None
        action = self._chunk[self._index].copy()
        self._index += 1
        return action, infer_ms

    def close(self) -> None:
        """No background work: the receding-horizon loop infers inline."""

    def _ensembled(self, chunk: np.ndarray, step: int) -> np.ndarray:
        """Blend every new-chunk row that also lies inside the previous chunk."""
        if not self._ensembling or self._prev_chunk is None:
            return chunk
        age = step - self._prev_start
        overlap = min(len(chunk), len(self._prev_chunk) - age)
        if overlap <= 0:
            return chunk
        blended = chunk.copy()
        for index in range(overlap):
            blended[index] = _blend(chunk[index], self._prev_chunk[age + index], age)
        return blended


class RtcChunkExecutor:
    """Real-time chunking: infer ahead in one worker thread and switch when ready."""

    def __init__(
        self, policy: PolicyPort, horizon: int, clock: Clock = time.monotonic, ensembling: bool = False
    ) -> None:
        if horizon < 1:
            raise ValueError("horizon (execute steps) must be positive")
        self._policy = policy
        self._horizon = horizon
        self._clock = clock
        self._ensembling = ensembling
        self._lead = min(2, max(1, horizon - 1))
        self._pool = ThreadPoolExecutor(max_workers=1)
        self._pending: Optional[Future] = None
        self._launch_step = 0
        self._chunk: Optional[np.ndarray] = None
        self._start = 0
        self._index = 0
        self._step = 0

    @property
    def horizon(self) -> int:
        return self._horizon

    def act(self, request: Mapping[str, Any]) -> Tuple[np.ndarray, Optional[float]]:
        """Return the next action; the switch row reports the inference it consumed."""
        step = self._step
        self._step += 1
        infer_ms: Optional[float] = None
        if self._chunk is None:
            chunk, infer_ms = self._blocking_infer(request)
            self._adopt(chunk, step, 0)
        if self._pending is not None and (self._pending.done() or self._index >= len(self._current())):
            chunk, infer_ms = self._consume_pending()
            self._switch(chunk, step)
        self._maybe_launch(request, step)
        if self._index >= len(self._current()):
            chunk, infer_ms = self._consume_pending()
            self._switch(chunk, step)
        action = self._current()[self._index].copy()
        self._index += 1
        return action, infer_ms

    def close(self) -> None:
        """Cancel a pending inference and release the worker without waiting for it."""
        pending = self._pending
        self._pending = None
        if pending is not None:
            pending.cancel()
        self._pool.shutdown(wait=False)

    def _blocking_infer(self, request: Mapping[str, Any]) -> Tuple[np.ndarray, float]:
        """Infer on the calling thread, timed with the injected clock."""
        started = self._clock()
        chunk = validate_chunk(self._policy.infer(request), self._horizon, full=True)
        return chunk, (self._clock() - started) * 1000.0

    def _maybe_launch(self, request: Mapping[str, Any], step: int) -> None:
        """Submit the next inference once the execute window reaches the lead point."""
        if self._pending is None and self._index >= self._horizon - self._lead:
            self._launch_step = step
            self._pending = self._pool.submit(self._infer_worker, request)

    def _infer_worker(self, request: Mapping[str, Any]) -> Tuple[np.ndarray, float]:
        """The one background inference; it times itself so the fake clock never races."""
        started = time.monotonic()
        chunk = validate_chunk(self._policy.infer(request), self._horizon, full=True)
        return chunk, (time.monotonic() - started) * 1000.0

    def _consume_pending(self) -> Tuple[np.ndarray, float]:
        """Wait for the pending inference; its launch step stays for the alignment."""
        pending = self._pending
        assert pending is not None
        self._pending = None
        return pending.result()

    def _current(self) -> np.ndarray:
        """The current chunk, asserted present for the type checker."""
        chunk = self._chunk
        assert chunk is not None
        return chunk

    def _switch(self, chunk: np.ndarray, step: int) -> None:
        """Adopt a completed chunk aligned to the global step it was launched from."""
        current = self._chunk
        assert current is not None
        index = max(0, min(step - self._launch_step, len(chunk) - 1))
        if self._ensembling:
            old_index = step - self._start
            if 0 <= old_index < len(current):
                chunk = chunk.copy()
                chunk[index] = _blend(chunk[index], current[old_index], old_index)
        self._adopt(chunk, self._launch_step, index)

    def _adopt(self, chunk: np.ndarray, start: int, index: int) -> None:
        self._chunk, self._start, self._index = chunk, start, index


def _blend(new_row: np.ndarray, old_row: np.ndarray, age: int) -> np.ndarray:
    """Exponentially age-weighted mean; the newer prediction has weight 1."""
    weight_old = float(np.exp(-AGE_DECAY_PER_STEP * age))
    return (new_row + weight_old * old_row) / (1.0 + weight_old)
