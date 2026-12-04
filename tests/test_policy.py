"""Tests for the policy port and its adapters."""

from __future__ import annotations

import sys
import unittest
from unittest import mock

import numpy as np

from m3_policy.policy import (
    MISSING_CLIENT_HINT,
    FakePolicy,
    OpenpiPolicy,
    PolicyError,
    PolicyPort,
    PolicyUnavailable,
)


class RecordingClient:
    def __init__(self, chunk: np.ndarray | None = None, error: BaseException | None = None) -> None:
        self.chunk = chunk if chunk is not None else np.zeros((10, 8))
        self.error = error
        self.observations: list[dict[str, object]] = []

    def infer(self, observation: dict[str, object]) -> dict[str, np.ndarray]:
        self.observations.append(observation)
        if self.error is not None:
            raise self.error
        return {"actions": self.chunk}


class TestFakePolicy(unittest.TestCase):
    def test_returns_deterministic_zero_chunks(self) -> None:
        policy = FakePolicy()
        first = policy.infer({"prompt": "pick"})["actions"]
        second = policy.infer({"prompt": "pick"})["actions"]
        self.assertEqual(first.shape, (15, 8))
        self.assertFalse(np.any(first))
        np.testing.assert_array_equal(first, second)
        self.assertEqual(policy.calls, 2)

    def test_satisfies_the_policy_port(self) -> None:
        self.assertIsInstance(FakePolicy(), PolicyPort)

    def test_rejects_degenerate_chunk_geometry(self) -> None:
        with self.assertRaises(ValueError):
            FakePolicy(chunk_size=0)


class TestOpenpiPolicy(unittest.TestCase):
    def test_missing_client_raises_policy_unavailable_with_install_hint(self) -> None:
        with mock.patch.dict(sys.modules, {"openpi_client": None}), self.assertRaises(PolicyUnavailable) as caught:
            OpenpiPolicy("127.0.0.1", 8000)
        self.assertIn("openpi-client", str(caught.exception))
        self.assertEqual(str(caught.exception), MISSING_CLIENT_HINT)

    def test_injected_client_receives_the_request_and_returns_the_chunk(self) -> None:
        client = RecordingClient()
        policy = OpenpiPolicy(client=client)
        chunk = policy.infer({"prompt": "pick"})["actions"]
        self.assertEqual(chunk.shape, (10, 8))
        self.assertEqual(client.observations, [{"prompt": "pick"}])
        self.assertIsInstance(policy, PolicyPort)

    def test_injected_client_does_not_import_openpi(self) -> None:
        with mock.patch.dict(sys.modules, {"openpi_client": None}):
            policy = OpenpiPolicy(client=RecordingClient())
            policy.infer({"prompt": "pick"})

    def test_inference_errors_become_policy_errors(self) -> None:
        policy = OpenpiPolicy(client=RecordingClient(error=RuntimeError("server exploded")))
        with self.assertRaises(PolicyError) as caught:
            policy.infer({"prompt": "pick"})
        self.assertIn("server exploded", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
