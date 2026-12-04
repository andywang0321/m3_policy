"""Tests for the episode loop, the TDD spec of the runner contract."""

from __future__ import annotations

import unittest

import numpy as np
from threepio import Disconnected

from m3_policy.runner import EpisodeConfig, EpisodeResult, run_episode
from tests.support import ChunkPolicy, FakeClock, FakeRobot, make_chunk, make_observation


def config(**overrides: object) -> EpisodeConfig:
    values: dict[str, object] = {
        "prompt": "pick up the cube",
        "max_steps": 4,
        "open_loop_horizon": 2,
        "prefetch": False,
    }
    values.update(overrides)
    return EpisodeConfig(**values)  # type: ignore[arg-type]


def joints_of(result: EpisodeResult) -> np.ndarray:
    return np.stack(result.actions)[:, :7]


class TestHorizon(unittest.TestCase):
    def test_executes_the_horizon_then_refreshes_the_chunk(self) -> None:
        policy = ChunkPolicy([make_chunk(value=0.1), make_chunk(value=0.2)])
        robot = FakeRobot()
        result = run_episode(robot, policy, config())
        self.assertEqual(result.steps, 4)
        self.assertEqual(policy.calls, 2, "two chunks of two actions cover four steps")
        np.testing.assert_allclose(joints_of(result), [[0.1] * 7] * 2 + [[0.2] * 7] * 2)
        self.assertFalse(result.aborted)
        self.assertIsNone(result.abort_reason)

    def test_prefetch_does_not_change_the_executed_sequence(self) -> None:
        policy = ChunkPolicy([make_chunk(value=0.1), make_chunk(value=0.2)])
        result = run_episode(FakeRobot(), policy, config(prefetch=True))
        np.testing.assert_allclose(joints_of(result), [[0.1] * 7] * 2 + [[0.2] * 7] * 2)
        self.assertFalse(result.aborted)

    def test_short_chunk_is_executed_before_refreshing(self) -> None:
        policy = ChunkPolicy([make_chunk(rows=5, value=0.1), make_chunk(value=0.2)])
        result = run_episode(FakeRobot(), policy, config(max_steps=2))
        self.assertEqual(result.steps, 2)
        self.assertEqual(policy.calls, 1)
        np.testing.assert_allclose(joints_of(result), [[0.1] * 7] * 2)

    def test_max_steps_stops_the_loop(self) -> None:
        policy = ChunkPolicy([make_chunk(rows=15, value=0.1)])
        robot = FakeRobot()
        result = run_episode(robot, policy, config(max_steps=3))
        self.assertEqual(result.steps, 3)
        self.assertEqual(len(robot.actions), 3)
        self.assertEqual(len(result.actions), 3)


class TestRequestAndActions(unittest.TestCase):
    def test_policy_receives_the_openpi_request_and_robot_receives_postprocessed_actions(self) -> None:
        policy = ChunkPolicy([make_chunk(value=0.6, gripper=0.9)])
        robot = FakeRobot()
        run_episode(robot, policy, config(max_steps=1))
        request = policy.observations[0]
        self.assertEqual(request["prompt"], "pick up the cube")
        self.assertEqual(request["observation/exterior_image_1_left"].shape, (224, 224, 3))
        self.assertNotIn("neodroid/tick", request)
        np.testing.assert_allclose(robot.actions[0][:7], [0.6] * 7)
        self.assertEqual(robot.actions[0][7], 1.0)

    def test_step_latency_and_policy_latency_are_recorded(self) -> None:
        clock = FakeClock(step_s=0.001)
        policy = ChunkPolicy([make_chunk()])
        result = run_episode(FakeRobot(), policy, config(max_steps=2), clock=clock)
        self.assertEqual(len(result.policy_latency_ms), 1)
        self.assertAlmostEqual(result.policy_latency_ms[0], 1.0, places=6)
        self.assertEqual(len(result.step_latency_ms), 2)
        self.assertGreater(result.duration_s, 0.0)

    def test_reset_is_called_once_per_episode(self) -> None:
        robot = FakeRobot()
        run_episode(robot, ChunkPolicy([make_chunk()]), config(max_steps=1))
        self.assertEqual(robot.resets, 1)


class TestWarnings(unittest.TestCase):
    def test_station_warnings_are_drained_and_recorded(self) -> None:
        robot = FakeRobot(warnings=["late_action", "late_action"])
        result = run_episode(robot, ChunkPolicy([make_chunk()]), config(max_steps=2))
        self.assertEqual(result.warnings, ("late_action", "late_action"))
        self.assertEqual(robot.last_warnings, [])


class TestAborts(unittest.TestCase):
    def test_station_error_returns_an_abort_value(self) -> None:
        robot = FakeRobot(error_at_step=2)
        result = run_episode(robot, ChunkPolicy([make_chunk()]), config(max_steps=5))
        self.assertTrue(result.aborted)
        self.assertEqual(result.abort_reason, "Disconnected: station lost")
        self.assertEqual(result.steps, 1)

    def test_reset_error_returns_an_abort_value_with_zero_steps(self) -> None:
        robot = FakeRobot(reset_error=Disconnected("reset failed"))
        result = run_episode(robot, ChunkPolicy([make_chunk()]), config())
        self.assertTrue(result.aborted)
        self.assertEqual(result.steps, 0)
        self.assertIn("reset failed", result.abort_reason or "")

    def test_malformed_chunk_returns_an_abort_value(self) -> None:
        result = run_episode(FakeRobot(), ChunkPolicy([np.zeros((3, 7))]), config())
        self.assertTrue(result.aborted)
        self.assertIn("ProtocolError", result.abort_reason or "")

    def test_malformed_observation_returns_an_abort_value(self) -> None:
        class BadObservationRobot(FakeRobot):
            def reset(self) -> dict[str, object]:
                return {"observation/joint_position": np.zeros(7)}

        result = run_episode(  # type: ignore[arg-type]
            BadObservationRobot(), ChunkPolicy([make_chunk()]), config()
        )
        self.assertTrue(result.aborted)
        self.assertIn("ObservationError", result.abort_reason or "")

    def test_keyboard_interrupt_returns_an_abort_value(self) -> None:
        robot = FakeRobot(interrupt_at_step=2)
        result = run_episode(robot, ChunkPolicy([make_chunk()]), config(max_steps=5))
        self.assertTrue(result.aborted)
        self.assertEqual(result.abort_reason, "interrupted")
        self.assertEqual(result.steps, 1)


class TestEpisodeConfig(unittest.TestCase):
    def test_invalid_values_are_rejected(self) -> None:
        for overrides in ({"prompt": ""}, {"max_steps": 0}, {"open_loop_horizon": 0}):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                config(**overrides)

    def test_observation_shape_helper_is_what_the_fake_sends(self) -> None:
        observation = make_observation()
        self.assertEqual(observation["observation/wrist_image_left"].shape, (180, 320, 3))


if __name__ == "__main__":
    unittest.main()
