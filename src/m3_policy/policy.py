"""The policy port and its openpi / fake adapters.

``openpi_client`` is imported lazily so ``python -m m3_policy --fake-policy``
and the offline tests work without the openpi client installed.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any, Protocol, runtime_checkable

import numpy as np

DEFAULT_CHUNK_SIZE = 15
ACTION_SIZE = 8
MISSING_CLIENT_HINT = (
    "openpi-client is not installed; install it into this venv with "
    "`uv pip install --python .venv/bin/python -e <openpi-checkout>/packages/openpi-client`"
)


class PolicyError(RuntimeError):
    """The policy failed to return an action chunk."""


class PolicyUnavailable(PolicyError):
    """The openpi client (or policy server) is not available."""


@runtime_checkable
class PolicyPort(Protocol):
    """A chunked policy: one ``infer`` returns an ``(N, 8)`` action chunk."""

    def infer(self, observation: Mapping[str, Any]) -> Any: ...


class _InferClient(Protocol):
    def infer(self, observation: Mapping[str, Any]) -> Any: ...


class _ClientClass(Protocol):
    def __call__(self, host: str, port: int) -> _InferClient: ...


class OpenpiPolicy:
    """Adapter over ``openpi_client.websocket_client_policy.WebsocketClientPolicy``."""

    def __init__(self, host: str = "127.0.0.1", port: int = 8000, client: _InferClient | None = None) -> None:
        self._host = host
        self._port = port
        self._client = client
        self._client_class: _ClientClass | None = None if client is not None else _load_client_class()

    def infer(self, observation: Mapping[str, Any]) -> Any:
        client = self._client if self._client is not None else self._connect()
        try:
            return client.infer(dict(observation))
        except PolicyError:
            raise
        except Exception as exc:
            raise PolicyError(f"policy inference failed: {exc}") from exc

    def _connect(self) -> _InferClient:
        if self._client_class is None:
            raise PolicyUnavailable("no openpi client class was loaded")
        client = self._client_class(self._host, self._port)
        self._client = client
        return client


class FakePolicy:
    """Deterministic zero chunks for offline exercises and CLI smoke tests."""

    def __init__(self, chunk_size: int = DEFAULT_CHUNK_SIZE, action_size: int = ACTION_SIZE) -> None:
        if chunk_size < 1 or action_size < 1:
            raise ValueError("chunk_size and action_size must be positive")
        self._chunk = np.zeros((chunk_size, action_size), dtype=np.float64)
        self.calls = 0

    def infer(self, observation: Mapping[str, Any]) -> dict[str, np.ndarray]:
        del observation
        self.calls += 1
        return {"actions": self._chunk.copy()}


def _load_client_class() -> _ClientClass:
    try:
        from openpi_client.websocket_client_policy import WebsocketClientPolicy
    except ImportError as exc:
        raise PolicyUnavailable(MISSING_CLIENT_HINT) from exc
    return WebsocketClientPolicy
