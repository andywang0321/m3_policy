"""Tests for the shared rollout loop."""

import unittest

import numpy as np

from m3_policy.runner import run_episode, run_episodes
from m3_policy.types import EpisodeConfig
from tests.support import FakeClock, FakePolicy, FakeRobot, make_chunk


class TestRunEpisode(unittest.TestCase):
    def test_runs_the_configured_number_of_steps(self) -> None:
        robot = FakeRobot(warnings=[["late_action"], [], []])
        policy = FakePolicy([make_chunk(15, value=0.1)])
        result = run_episode(robot, policy, EpisodeConfig("pick", max_steps=5, open_loop_horizon=2), FakeClock())
        self.assertIsNone(result.error)
        self.assertEqual(len(result.steps), 5)
        self.assertEqual(robot.resets, 1)
        self.assertEqual(len(robot.actions), 5)
        self.assertEqual([step.inferred for step in result.steps], [True, False, True, False, True])
        self.assertEqual(policy.calls, 3)
        self.assertEqual(result.steps[0].warnings, ("late_action",))

    def test_records_the_observation_before_each_action(self) -> None:
        robot = FakeRobot()
        policy = FakePolicy([make_chunk(4, value=0.0)])
        result = run_episode(robot, policy, EpisodeConfig("pick", max_steps=3, open_loop_horizon=4))
        self.assertEqual(result.steps[0].joint_position, tuple([0.0] * 7))
        self.assertAlmostEqual(result.steps[1].joint_position[0], 0.1)
        self.assertAlmostEqual(result.steps[2].joint_position[0], 0.2)

    def test_expected_failure_becomes_a_result_value(self) -> None:
        robot = FakeRobot(error_at_step=2)
        policy = FakePolicy([make_chunk(4)])
        result = run_episode(robot, policy, EpisodeConfig("pick", max_steps=5, open_loop_horizon=4))
        self.assertEqual(len(result.steps), 1)
        self.assertIn("RuntimeError: injected station failure", result.error or "")

    def test_keyboard_interrupt_is_not_swallowed(self) -> None:
        class InterruptingRobot(FakeRobot):
            def step(self, action, cycle_started_s):
                raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            run_episode(
                InterruptingRobot(),
                FakePolicy([make_chunk(4)]),
                EpisodeConfig("pick", max_steps=2, open_loop_horizon=4),
            )

    def test_cycle_start_precedes_inference(self) -> None:
        clock = FakeClock(step_s=0.001)

        class SlowPolicy(FakePolicy):
            def infer(self, request):
                clock.now += 0.5  # a deliberately slow policy call
                return super().infer(request)

        robot = FakeRobot()
        policy = SlowPolicy([make_chunk(4)])
        result = run_episode(
            robot,
            policy,
            EpisodeConfig("pick", max_steps=1, open_loop_horizon=4),
            clock,
        )
        # The official adapter must receive the cycle start before inference,
        # so its pace is max(1/15 s, elapsed), not 1/15 s + inference time.
        self.assertEqual(robot.cycle_starts[0], 0.001)
        self.assertGreaterEqual(clock.now, 0.5)
        self.assertEqual(result.steps[0].t_wall_s, 0.001)

    def test_runs_multiple_episodes(self) -> None:
        robot = FakeRobot()
        policy = FakePolicy([make_chunk(4)])
        configs = (
            EpisodeConfig("a", max_steps=1, open_loop_horizon=4),
            EpisodeConfig("b", max_steps=2, open_loop_horizon=4),
        )
        results = run_episodes(robot, policy, configs)
        self.assertEqual([len(result.steps) for result in results], [1, 2])
        self.assertEqual(robot.resets, 2)


class TestStepRecords(unittest.TestCase):
    def test_actions_are_postprocessed(self) -> None:
        chunk = np.full((4, 8), 2.0, dtype=np.float32)
        robot = FakeRobot()
        result = run_episode(robot, FakePolicy([chunk]), EpisodeConfig("pick", max_steps=1, open_loop_horizon=4))
        self.assertEqual(result.steps[0].action[-1], 1.0)
        self.assertEqual(result.steps[0].action[0], 1.0)


if __name__ == "__main__":
    unittest.main()
