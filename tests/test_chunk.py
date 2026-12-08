"""Tests for receding-horizon chunk execution."""

import unittest

import numpy as np

from m3_policy.chunk import ActionChunkExecutor
from tests.support import FakeClock, FakePolicy, make_chunk


class TestActionChunkExecutor(unittest.TestCase):
    def test_infers_only_when_the_chunk_is_spent(self) -> None:
        policy = FakePolicy([make_chunk(15, value=0.1)])
        executor = ActionChunkExecutor(policy, horizon=3, clock=FakeClock(step_s=0.01))
        inferred = [executor.act({})[1] is not None for _ in range(7)]
        self.assertEqual(inferred, [True, False, False, True, False, False, True])
        self.assertEqual(policy.calls, 3)

    def test_returns_the_inference_latency(self) -> None:
        executor = ActionChunkExecutor(FakePolicy([make_chunk(4)]), horizon=2, clock=FakeClock(step_s=0.005))
        _, infer_ms = executor.act({})
        self.assertAlmostEqual(infer_ms or 0.0, 5.0)

    def test_returns_rows_in_order(self) -> None:
        chunk = make_chunk(4, value=0.0)
        chunk[:, 0] = np.arange(4, dtype=np.float32)
        executor = ActionChunkExecutor(FakePolicy([chunk]), horizon=4)
        actions = [executor.act({})[0][0] for _ in range(4)]
        self.assertEqual(actions, [0.0, 1.0, 2.0, 3.0])

    def test_propagates_chunk_validation_errors(self) -> None:
        executor = ActionChunkExecutor(FakePolicy([make_chunk(2)]), horizon=8)
        with self.assertRaises(ValueError):
            executor.act({})

    def test_rejects_a_non_positive_horizon(self) -> None:
        with self.assertRaises(ValueError):
            ActionChunkExecutor(FakePolicy([make_chunk(2)]), horizon=0)


if __name__ == "__main__":
    unittest.main()
