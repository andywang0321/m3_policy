"""Tests for the shared rollout loop: pacing, observation timing, and records."""

import math
import unittest

import numpy as np

from m3_policy.runner import run_episode, run_episodes
from m3_policy.types import EpisodeConfig, StepRecord
from tests.support import (
    FakeClock,
    FakePolicy,
    FakeRobot,
    FakeSleep,
    make_chunk,
    make_observation,
)

PERIOD_S = 1.0 / 15.0


def _episode(robot: FakeRobot, policy: FakePolicy, config: EpisodeConfig, clock: FakeClock) -> tuple:
    """Run one episode on a fake clock and return the result plus the sleep recorder."""
    sleeper = FakeSleep(clock)
    result = run_episode(robot, policy, config, clock, sleep=sleeper)
    return result, sleeper


def _timed_robot(clock: FakeClock) -> FakeRobot:
    return FakeRobot(clock=clock, observe_duration_s=0.005, step_duration_s=0.010)


class TestLoopPacing(unittest.TestCase):
    def test_nominal_period_is_one_fifteenth_of_a_second(self) -> None:
        clock = FakeClock()
        robot = _timed_robot(clock)
        policy = FakePolicy([make_chunk(4, value=0.1)], clock=clock, infer_duration_s=0.005)
        result, sleeper = _episode(robot, policy, EpisodeConfig("pick", max_steps=3, open_loop_horizon=1), clock)
        t_apply = [step.t_apply_s for step in result.steps]
        self.assertAlmostEqual(t_apply[1] - t_apply[0], PERIOD_S, places=9)
        self.assertAlmostEqual(t_apply[2] - t_apply[1], PERIOD_S, places=9)
        self.assertEqual(len(sleeper.requests), 3)
        for request in sleeper.requests:
            self.assertAlmostEqual(request, PERIOD_S - 0.020, places=9)

    def test_control_rate_sets_the_command_period(self) -> None:
        clock = FakeClock()
        robot = _timed_robot(clock)
        policy = FakePolicy([make_chunk(4, value=0.1)], clock=clock, infer_duration_s=0.005)
        config = EpisodeConfig("pick", max_steps=3, open_loop_horizon=1, control_hz=10.0)
        result, sleeper = _episode(robot, policy, config, clock)
        t_apply = [step.t_apply_s for step in result.steps]
        self.assertAlmostEqual(t_apply[1] - t_apply[0], 0.100, places=9)
        self.assertAlmostEqual(t_apply[2] - t_apply[1], 0.100, places=9)
        for request in sleeper.requests:
            self.assertAlmostEqual(request, 0.100 - 0.020, places=9)

    def test_observation_is_taken_at_the_cycle_start(self) -> None:
        clock = FakeClock()
        robot = _timed_robot(clock)
        policy = FakePolicy([make_chunk(4)], clock=clock, infer_duration_s=0.005)
        result, _ = _episode(robot, policy, EpisodeConfig("pick", max_steps=3, open_loop_horizon=1), clock)
        for observed, step in zip(robot.observe_times, result.steps):
            self.assertAlmostEqual(observed, step.t_wall_s, places=9)
            self.assertGreaterEqual(step.t_apply_s, step.t_wall_s)

    def test_inference_overrun_is_not_compensated(self) -> None:
        clock = FakeClock()
        robot = _timed_robot(clock)
        policy = FakePolicy([make_chunk(4)], clock=clock, infer_duration_s=0.080)
        result, sleeper = _episode(robot, policy, EpisodeConfig("pick", max_steps=2, open_loop_horizon=1), clock)
        first, second = result.steps
        self.assertAlmostEqual(second.t_apply_s - first.t_apply_s, 0.095, places=9)
        self.assertGreater(second.t_apply_s - first.t_apply_s, PERIOD_S)
        self.assertEqual(sleeper.requests, [])

    def test_hold_prev_measures_the_previous_apply_interval(self) -> None:
        clock = FakeClock()
        robot = _timed_robot(clock)
        policy = FakePolicy([make_chunk(4)], clock=clock, infer_duration_s=0.005)
        result, _ = _episode(robot, policy, EpisodeConfig("pick", max_steps=4, open_loop_horizon=1), clock)
        steps = result.steps
        self.assertEqual(steps[0].hold_prev_ms, -1.0)
        for previous, current in zip(steps, steps[1:]):
            expected = (current.t_apply_s - previous.t_apply_s) * 1000.0
            self.assertAlmostEqual(current.hold_prev_ms, expected, places=6)
            self.assertAlmostEqual(current.hold_prev_ms, 1000.0 * PERIOD_S, places=2)


class TestEpisodeConfig(unittest.TestCase):
    def test_rejects_non_positive_or_non_finite_control_rate(self) -> None:
        for bad in (0.0, -15.0, float("nan"), float("inf"), True):
            with self.assertRaises(ValueError):
                EpisodeConfig("pick", control_hz=bad)  # type: ignore[arg-type]

    def test_default_rate_is_fifteen_hertz(self) -> None:
        self.assertEqual(EpisodeConfig("pick").control_hz, 15.0)

    def test_default_loop_is_receding_horizon_without_ensembling(self) -> None:
        config = EpisodeConfig("pick")
        self.assertEqual(config.loop, "rh")
        self.assertFalse(config.ensembling)
        self.assertEqual(config.open_loop_horizon, 8)

    def test_rejects_an_unknown_loop(self) -> None:
        with self.assertRaises(ValueError):
            EpisodeConfig("pick", loop="async")

    def test_rejects_non_positive_execute_steps(self) -> None:
        with self.assertRaises(ValueError):
            EpisodeConfig("pick", open_loop_horizon=0)

    def test_rejects_non_boolean_ensembling(self) -> None:
        with self.assertRaises(ValueError):
            EpisodeConfig("pick", ensembling=1)  # type: ignore[arg-type]


class TestRunEpisode(unittest.TestCase):
    def test_runs_the_configured_number_of_steps(self) -> None:
        clock = FakeClock()
        robot = FakeRobot(warnings=[["late_action"]], clock=clock)
        policy = FakePolicy([make_chunk(15, value=0.1)], clock=clock)
        result, _ = _episode(robot, policy, EpisodeConfig("pick", max_steps=5, open_loop_horizon=2), clock)
        self.assertIsNone(result.error)
        self.assertEqual(len(result.steps), 5)
        self.assertEqual(robot.resets, 1)
        self.assertEqual(len(robot.actions), 5)
        self.assertEqual([step.inferred for step in result.steps], [True, False, True, False, True])
        self.assertEqual(policy.calls, 3)
        self.assertEqual(result.steps[0].warnings, ("late_action",))

    def test_records_the_observation_before_each_action(self) -> None:
        clock = FakeClock()
        robot = FakeRobot(clock=clock)
        policy = FakePolicy([make_chunk(4)], clock=clock)
        result, _ = _episode(robot, policy, EpisodeConfig("pick", max_steps=3, open_loop_horizon=4), clock)
        self.assertEqual(result.steps[0].joint_position, tuple([0.0] * 7))
        self.assertAlmostEqual(result.steps[1].joint_position[0], 0.1)
        self.assertAlmostEqual(result.steps[2].joint_position[0], 0.2)

    def test_expected_failure_becomes_a_result_value(self) -> None:
        clock = FakeClock()
        robot = FakeRobot(error_at_step=2, clock=clock)
        policy = FakePolicy([make_chunk(4)], clock=clock)
        result, _ = _episode(robot, policy, EpisodeConfig("pick", max_steps=5, open_loop_horizon=4), clock)
        self.assertEqual(len(result.steps), 1)
        self.assertIn("RuntimeError: injected station failure", result.error or "")

    def test_keyboard_interrupt_is_not_swallowed(self) -> None:
        class InterruptingRobot(FakeRobot):
            def step(self, action, cycle_started_s=None):
                raise KeyboardInterrupt

        clock = FakeClock()
        with self.assertRaises(KeyboardInterrupt):
            _episode(
                InterruptingRobot(clock=clock),
                FakePolicy([make_chunk(4)], clock=clock),
                EpisodeConfig("pick", max_steps=2, open_loop_horizon=4),
                clock,
            )

    def test_runs_multiple_episodes(self) -> None:
        clock = FakeClock()
        sleeper = FakeSleep(clock)
        robot = FakeRobot(clock=clock)
        policy = FakePolicy([make_chunk(4)], clock=clock)
        configs = (
            EpisodeConfig("a", max_steps=1, open_loop_horizon=4),
            EpisodeConfig("b", max_steps=2, open_loop_horizon=4),
        )
        results = run_episodes(robot, policy, configs, clock=clock, sleep=sleeper)
        self.assertEqual([len(result.steps) for result in results], [1, 2])
        self.assertEqual(robot.resets, 2)


class TestRtcLoop(unittest.TestCase):
    def test_rtc_episode_runs_and_switches_without_deadlock(self) -> None:
        clock = FakeClock()
        robot = FakeRobot(clock=clock)
        policy = FakePolicy([make_chunk(15, value=0.1), make_chunk(15, value=0.2)])
        config = EpisodeConfig("pick", max_steps=12, open_loop_horizon=4, loop="rtc")
        result, _ = _episode(robot, policy, config, clock)
        self.assertIsNone(result.error)
        self.assertEqual(len(result.steps), 12)
        self.assertEqual(len(robot.actions), 12)
        self.assertTrue(result.steps[0].inferred)


class TestStepRecords(unittest.TestCase):
    def test_actions_are_postprocessed(self) -> None:
        clock = FakeClock()
        chunk = np.full((4, 8), 2.0, dtype=np.float32)
        result, _ = _episode(FakeRobot(clock=clock), FakePolicy([chunk], clock=clock), _config(1), clock)
        self.assertEqual(result.steps[0].action[-1], 1.0)
        self.assertEqual(result.steps[0].action[0], 1.0)

    def test_old_step_record_constructors_keep_working(self) -> None:
        record = StepRecord(
            step=0,
            t_wall_s=0.0,
            inferred=False,
            policy_infer_ms=0.0,
            step_ms=1.0,
            action=tuple([0.0] * 8),
            joint_position=tuple([0.0] * 7),
            gripper_position=0.5,
            warnings=(),
        )
        self.assertTrue(math.isnan(record.t_apply_s))
        self.assertEqual(record.hold_prev_ms, -1.0)
        self.assertEqual(record.joint_velocity, ())
        self.assertEqual(record.joint_target, ())

    def test_records_joint_velocity_from_the_observation(self) -> None:
        clock = FakeClock()
        observation = make_observation(seed=0, joint_velocity=np.full(7, 0.25, dtype=np.float32))
        robot = FakeRobot(observations=[observation], clock=clock)
        result, _ = _episode(robot, FakePolicy([make_chunk(4)], clock=clock), _config(1), clock)
        self.assertEqual(result.steps[0].joint_velocity, tuple([0.25] * 7))
        # The observation's target belongs to the previous command, so the current row reconstructs.
        self.assertEqual(result.steps[0].joint_target, tuple([0.0] * 7))

    def test_measured_target_is_backfilled_from_the_next_observation(self) -> None:
        clock = FakeClock()
        observations = [
            make_observation(seed=0, joint_target=np.full(7, 9.0, dtype=np.float32)),
            make_observation(seed=1, joint_target=np.full(7, 1.0, dtype=np.float32)),
        ]
        robot = FakeRobot(observations=observations, clock=clock)
        result, _ = _episode(robot, FakePolicy([make_chunk(8)], clock=clock), _config(2), clock)
        # The reset observation target (9.0) is never used; row 0 gets cycle 1's measured 1.0.
        self.assertEqual(result.steps[0].joint_target, tuple([1.0] * 7))
        # The last row has no later observation, so it keeps its reconstruction from q=0.1.
        for value in result.steps[1].joint_target:
            self.assertAlmostEqual(value, 0.1)

    def test_target_is_reconstructed_when_the_stack_has_none(self) -> None:
        clock = FakeClock()
        chunk = np.full((2, 8), 0.5, dtype=np.float32)
        robot = FakeRobot(observations=[make_observation(seed=2)], clock=clock)
        result, _ = _episode(robot, FakePolicy([chunk], clock=clock), _config(1), clock)
        target = result.steps[0].joint_target
        self.assertEqual(len(target), 7)
        self.assertEqual(result.steps[0].joint_velocity, ())
        self.assertAlmostEqual(target[0], 0.2 + 0.2 * 0.5)
        self.assertAlmostEqual(target[1], 0.2 + 0.2 * 0.5)

    def test_observation_rejects_a_wrongly_sized_velocity(self) -> None:
        with self.assertRaises(ValueError):
            make_observation(joint_velocity=np.zeros(6, dtype=np.float32))

    def test_observation_rejects_a_wrongly_sized_target(self) -> None:
        with self.assertRaises(ValueError):
            make_observation(joint_target=np.zeros(8, dtype=np.float32))


def _config(max_steps: int) -> EpisodeConfig:
    return EpisodeConfig("pick", max_steps=max_steps, open_loop_horizon=1)


if __name__ == "__main__":
    unittest.main()
