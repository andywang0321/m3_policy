"""Tests for action-chunk execution: receding horizon, RTC, and ensembling."""

import math
import time
import unittest

import numpy as np

from m3_policy.chunk import ActionChunkExecutor, RtcChunkExecutor, create_executor
from tests.support import FakeClock, FakePolicy, GatedPolicy, make_chunk


def _blended(new: float, old: float, age: int) -> float:
    """The documented exponential age-weighted average of two predictions."""
    weight_old = math.exp(-0.01 * age)
    return (new + weight_old * old) / (1.0 + weight_old)


def _wait_for_pending(executor: RtcChunkExecutor, timeout_s: float = 5.0) -> None:
    """Wait until the RTC worker has a finished future or no future at all."""
    deadline = time.monotonic() + timeout_s
    while executor._pending is not None and not executor._pending.done():
        if time.monotonic() > deadline:
            raise AssertionError("the pending inference never finished")
        time.sleep(0.001)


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

    def test_ensembling_blends_overlapping_rows_and_leaves_the_rest_alone(self) -> None:
        first = make_chunk(5)
        first[:, 0] = np.arange(5, dtype=np.float32)
        second = make_chunk(5)
        second[:, 0] = 10.0 + np.arange(5, dtype=np.float32)
        executor = ActionChunkExecutor(FakePolicy([first, second]), horizon=3, ensembling=True)
        rows = []
        for _ in range(6):
            action, infer_ms = executor.act({})
            rows.append((float(action[0]), infer_ms is not None))
        # Chunk one executes its three rows unchanged; chunk two starts at step 3
        # and its rows 0, 1 overlap chunk one's rows 3, 4 (age 3 steps).
        self.assertEqual(rows[:3], [(0.0, True), (1.0, False), (2.0, False)])
        self.assertAlmostEqual(rows[3][0], _blended(10.0, 3.0, 3), places=6)
        self.assertAlmostEqual(rows[4][0], _blended(11.0, 4.0, 3), places=6)
        self.assertEqual(rows[5], (12.0, False))  # step 5 is outside the previous chunk

    def test_ensembling_off_returns_the_raw_new_chunk(self) -> None:
        first = make_chunk(5)
        first[:, 0] = np.arange(5, dtype=np.float32)
        second = make_chunk(5)
        second[:, 0] = 10.0 + np.arange(5, dtype=np.float32)
        executor = ActionChunkExecutor(FakePolicy([first, second]), horizon=3)
        actions = [float(executor.act({})[0][0]) for _ in range(6)]
        self.assertEqual(actions, [0.0, 1.0, 2.0, 10.0, 11.0, 12.0])


class TestCreateExecutor(unittest.TestCase):
    def test_defaults_to_receding_horizon_without_ensembling(self) -> None:
        executor = create_executor(FakePolicy([make_chunk(15)]), 8)
        self.assertIsInstance(executor, ActionChunkExecutor)

    def test_selects_real_time_chunking(self) -> None:
        executor = create_executor(FakePolicy([make_chunk(15)]), 4, "rtc", True)
        self.assertIsInstance(executor, RtcChunkExecutor)
        executor.close()

    def test_rejects_an_unknown_loop(self) -> None:
        with self.assertRaises(ValueError):
            create_executor(FakePolicy([make_chunk(15)]), 8, "async")


class TestRtcChunkExecutor(unittest.TestCase):
    def _executor(self, policy: FakePolicy, horizon: int, ensembling: bool = False) -> RtcChunkExecutor:
        return RtcChunkExecutor(policy, horizon, ensembling=ensembling)

    def test_launches_at_the_lead_point_and_keeps_the_current_chunk_while_gated(self) -> None:
        old = make_chunk(15)
        old[:, 0] = np.arange(15, dtype=np.float32) / 100.0
        new = make_chunk(15)
        new[:, 0] = 1.0 + np.arange(15, dtype=np.float32) / 100.0
        policy = GatedPolicy([old, new])
        executor = self._executor(policy, horizon=4)
        rows = []
        for _ in range(5):
            action, infer_ms = executor.act({})
            rows.append((round(float(action[0]), 6), infer_ms is not None))
        # lead = min(2, max(1, E - 1)) = 2: the background infer starts at index 2.
        self.assertEqual(rows, [(0.0, True), (0.01, False), (0.02, False), (0.03, False), (0.04, False)])
        policy.gate.set()
        self.assertTrue(policy.finished.wait(5.0))
        self.assertEqual(policy.calls, 2)
        _wait_for_pending(executor)
        action, infer_ms = executor.act({})  # global step 5, launched at step 2
        self.assertAlmostEqual(float(action[0]), 1.03, places=6)
        self.assertIsNotNone(infer_ms)
        executor.close()

    def test_keeps_executing_past_the_horizon_until_the_chunk_is_exhausted(self) -> None:
        old = make_chunk(5)
        old[:, 0] = np.arange(5, dtype=np.float32) / 100.0
        new = make_chunk(5)
        new[:, 0] = 1.0 + np.arange(5, dtype=np.float32) / 100.0
        policy = GatedPolicy([old, new])
        executor = self._executor(policy, horizon=3)
        # E = 3, lead = 2: launch at index 1, then execute rows 1..4 of the full chunk.
        rows = []
        for _ in range(5):
            action, infer_ms = executor.act({})
            rows.append((round(float(action[0]), 6), infer_ms is not None))
        self.assertEqual(rows, [(0.0, True), (0.01, False), (0.02, False), (0.03, False), (0.04, False)])
        policy.gate.set()
        self.assertTrue(policy.finished.wait(5.0))
        action, infer_ms = executor.act({})  # step 5 blocks on the exhausted chunk
        self.assertAlmostEqual(float(action[0]), 1.04, places=6)  # aligned: 5 - launch step 1
        self.assertIsNotNone(infer_ms)
        executor.close()

    def test_ensembling_blends_the_switch_row_with_the_old_prediction(self) -> None:
        old = make_chunk(15)
        old[:, 0] = np.arange(15, dtype=np.float32) / 100.0
        new = make_chunk(15)
        new[:, 0] = 1.0 + np.arange(15, dtype=np.float32) / 100.0
        policy = GatedPolicy([old, new])
        executor = self._executor(policy, horizon=4, ensembling=True)
        for _ in range(5):
            executor.act({})
        policy.gate.set()
        self.assertTrue(policy.finished.wait(5.0))
        _wait_for_pending(executor)
        action, infer_ms = executor.act({})  # global step 5, launched at step 2, old index 5
        self.assertAlmostEqual(float(action[0]), _blended(1.03, 0.05, 5), places=6)
        self.assertIsNotNone(infer_ms)
        executor.close()

    def test_close_does_not_wait_for_a_pending_inference(self) -> None:
        policy = GatedPolicy([make_chunk(15), make_chunk(15)])
        executor = self._executor(policy, horizon=4)
        for _ in range(3):
            executor.act({})  # step 2 launched the gated background inference
        self.assertTrue(policy.started.wait(5.0))
        started = time.monotonic()
        executor.close()
        self.assertLess(time.monotonic() - started, 1.0)
        policy.gate.set()
        self.assertTrue(policy.finished.wait(5.0))


if __name__ == "__main__":
    unittest.main()
