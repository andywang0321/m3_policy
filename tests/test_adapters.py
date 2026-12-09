"""Offline adapter tests with fake ``droid`` and ``threepio`` modules."""

import sys
import time
import types
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from m3_policy.neodroid import NeodroidRobot
from m3_policy.official import OfficialRobot
from m3_policy.runner import run_episode
from m3_policy.types import EpisodeConfig
from tests.support import FakeClock, FakePolicy, FakeSleep, make_chunk


def _images() -> dict:
    wrist = np.zeros((180, 320, 3), dtype=np.uint8)
    wrist[..., 0] = 10
    wrist[..., 1] = 20
    wrist[..., 2] = 30
    exterior = np.zeros((180, 320, 3), dtype=np.uint8)
    exterior[..., 2] = 40
    return {"image": {"wrist_left": wrist, "exterior_left": exterior}}


class _FakeCameraReader:
    def disable_cameras(self) -> None:
        return


class _FakeDroidEnv:
    def __init__(self, **kwargs) -> None:
        self.kwargs = kwargs
        self.actions = []
        self.resets = 0
        self.observation_calls = 0
        self.camera_reader = _FakeCameraReader()

    def reset(self) -> None:
        self.resets += 1

    def get_observation(self) -> dict:
        self.observation_calls += 1
        observation = _images()
        observation["robot_state"] = {
            "joint_positions": [0.1 * self.observation_calls] * 7,
            "gripper_position": 0.3,
            "joint_velocities": [0.5] * 7,
        }
        return observation

    def step(self, action) -> None:
        self.actions.append(np.asarray(action))


class _FakeThreepioRobot:
    declared_observations: dict = {}
    # ``None`` models a station that predates the T6 ``cadence`` spec field.
    cadence = "clock"

    def __init__(self, host: str, port: int, rate: float) -> None:
        self.host, self.port, self.rate = host, port, rate
        self.actions, self.holds, self.spec_calls, self._ticks = [], [], 0, 0
        self.manifest = SimpleNamespace(
            station="droid",
            api_version="1.0",
            rate_hz=15.0,
            observations=dict(self.declared_observations),
        )
        self._warnings, self._extra = ["late_action"], {}

    def spec(self) -> dict:
        self.spec_calls += 1
        data = {"achieved_rate_hz": 15.0, "tick_jitter_ms": 0.5}
        if self.cadence is not None:
            data["cadence"] = self.cadence
        return data

    def reset(self) -> dict:
        self._ticks = 0
        return self._observation(0.0)

    def step(self, action=None) -> dict:
        if action is None:
            self.holds.append(None)
        else:
            self.actions.append(np.asarray(action))
        self._ticks += 1
        return self._observation(0.1 * self._ticks)

    @property
    def last_warnings(self):
        return list(self._warnings)

    def close(self) -> None:
        return

    def _observation(self, joint: float) -> dict:
        observation = {
            "observation/wrist_image_left": np.zeros((180, 320, 3), dtype=np.uint8),
            "observation/exterior_image_1_left": np.zeros((180, 320, 3), dtype=np.uint8),
            "observation/joint_position": np.full((7,), joint, dtype=np.float32),
            "observation/gripper_position": np.array([0.4], dtype=np.float32),
        }
        observation.update(self._extra)
        return observation


class _FakeThreepioWithTargets(_FakeThreepioRobot):
    declared_observations = {
        "observation/joint_velocity": object(),
        "observation/joint_target": object(),
    }

    def __init__(self, host: str, port: int, rate: float) -> None:
        super().__init__(host, port, rate)
        self._extra = {
            "observation/joint_velocity": np.full(7, 0.25, dtype=np.float32),
            "observation/joint_target": np.full(7, 0.5, dtype=np.float32),
        }


def _with_droid_env():
    fake_droid = types.ModuleType("droid")
    fake_robot_env = types.ModuleType("droid.robot_env")
    fake_robot_env.RobotEnv = _FakeDroidEnv
    modules = {"droid": fake_droid, "droid.robot_env": fake_robot_env}
    return mock.patch.dict(sys.modules, modules)


def _with_threepio(robot_class=_FakeThreepioRobot):
    fake_threepio = types.ModuleType("threepio")
    fake_threepio.Robot = robot_class
    return mock.patch.dict(sys.modules, {"threepio": fake_threepio})


def _with_cadence(cadence):
    """Report ``cadence`` from the fake spec; ``None`` drops the T6 field."""
    return mock.patch.object(_FakeThreepioRobot, "cadence", cadence)


class TestOfficialAdapter(unittest.TestCase):
    def test_builds_robot_env_and_converts_bgr_to_rgb(self) -> None:
        with _with_droid_env():
            robot = OfficialRobot()
            self.assertEqual(robot._env.kwargs["action_space"], "joint_velocity")
            self.assertEqual(robot._env.kwargs["gripper_action_space"], "position")
            self.assertFalse(robot._env.kwargs["do_reset"])
            observation = robot.reset()
        self.assertEqual(observation.wrist_image[0, 0].tolist(), [30, 20, 10])
        self.assertEqual(observation.joint_position.shape, (7,))
        self.assertAlmostEqual(observation.gripper_position, 0.3)
        np.testing.assert_allclose(observation.joint_velocity, np.full(7, 0.5, dtype=np.float32))
        self.assertIsNone(observation.joint_target)

    def test_runner_rows_are_reconstructed_without_a_measured_target(self) -> None:
        clock = FakeClock()
        with _with_droid_env():
            robot = OfficialRobot()
            result = run_episode(
                robot,
                FakePolicy([make_chunk(4, value=0.5)], clock=clock),
                EpisodeConfig("pick", max_steps=2, open_loop_horizon=1),
                clock,
                sleep=FakeSleep(clock),
            )
            measured = robot.observe().joint_target
        self.assertIsNone(measured)
        # q is 0.1 * get_observation call: 0.2 then 0.3; target = q + 0.2 * 0.5.
        for step, expected in zip(result.steps, [0.3, 0.4]):
            self.assertEqual(len(step.joint_target), 7)
            self.assertAlmostEqual(step.joint_target[0], expected)

    def test_reset_moves_the_env_and_returns_the_first_observation(self) -> None:
        with _with_droid_env():
            robot = OfficialRobot()
            observation = robot.reset()
            resets = robot._env.resets
        self.assertEqual(resets, 1)
        self.assertAlmostEqual(observation.joint_position[0], 0.1)

    def test_observe_returns_a_fresh_state(self) -> None:
        with _with_droid_env():
            robot = OfficialRobot()
            before = robot.observe()
            after = robot.observe()
        self.assertAlmostEqual(before.joint_position[0], 0.1)
        self.assertAlmostEqual(after.joint_position[0], 0.2)

    def test_step_only_sends_the_action(self) -> None:
        with _with_droid_env():
            robot = OfficialRobot()
            env = robot._env
            robot.observe()
            observed = env.observation_calls
            with mock.patch.object(time, "sleep") as sleep:
                result = robot.step(np.zeros(8, dtype=np.float32))
        self.assertIsNone(result)
        sleep.assert_not_called()
        self.assertEqual(env.observation_calls, observed)
        self.assertEqual(len(env.actions), 1)


class TestNeodroidAdapter(unittest.TestCase):
    def test_maps_the_station_keys(self) -> None:
        with _with_threepio():
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            observation = robot.reset()
            robot.step(np.zeros(8, dtype=np.float64))
            warnings = robot.drain_warnings()
            details = robot.details()
        self.assertAlmostEqual(observation.gripper_position, 0.4)
        self.assertEqual(observation.joint_position.shape, (7,))
        self.assertIsNone(observation.joint_velocity)
        self.assertIsNone(observation.joint_target)
        self.assertEqual(warnings, ["late_action"])
        self.assertEqual(details["station"], "droid")
        self.assertEqual(details["control_rate_hz"], "15")
        self.assertEqual(details["joint_target"], "reconstructed")

    def test_details_reports_reconstructed_when_the_station_declares_no_target(self) -> None:
        with _with_threepio():
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            details = robot.details()["joint_target"]
        self.assertEqual(details, "reconstructed")

    def test_details_reports_measured_when_the_station_declares_the_key(self) -> None:
        with _with_threepio(_FakeThreepioWithTargets):
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            details = robot.details()["joint_target"]
        self.assertEqual(details, "measured")

    def test_observe_returns_the_cached_observation(self) -> None:
        with _with_threepio():
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            initial = robot.reset()
            cached = robot.observe()
            robot.step(np.zeros(8, dtype=np.float64))
            updated = robot.observe()
        self.assertAlmostEqual(initial.joint_position[0], 0.0)
        self.assertAlmostEqual(cached.joint_position[0], 0.0)
        self.assertAlmostEqual(updated.joint_position[0], 0.1)

    def test_clock_cadence_observe_returns_the_cache_without_a_hold(self) -> None:
        for station_cadence in ("clock", None):
            with _with_threepio(), _with_cadence(station_cadence):
                robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
                initial = robot.reset()
                first = robot.observe()
                second = robot.observe()
                station = robot._robot
            self.assertIs(first, initial)
            self.assertIs(second, initial)
            self.assertEqual(station.holds, [])
            self.assertEqual(station.spec_calls, 1)
            self.assertEqual(robot.details()["cadence"], "clock")

    def test_client_cadence_observe_holds_for_a_fresh_observation(self) -> None:
        with _with_threepio(), _with_cadence("client"):
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            reset = robot.reset()
            first = robot.observe()
            action = np.arange(8, dtype=np.float64)
            robot.step(action)
            second = robot.observe()
            station = robot._robot
        self.assertEqual(station.spec_calls, 1)
        # One hold per observe; the command is still sent exactly once.
        self.assertEqual(station.holds, [None, None])
        self.assertEqual(len(station.actions), 1)
        np.testing.assert_allclose(station.actions[0], action)
        np.testing.assert_allclose(
            [reset.joint_position[0], first.joint_position[0], second.joint_position[0]], [0.0, 0.1, 0.3]
        )

    def test_details_report_the_station_cadence_and_the_declared_target(self) -> None:
        with _with_threepio(_FakeThreepioWithTargets), _with_cadence("client"):
            client = NeodroidRobot("10.42.0.1", 9090, 15.0).details()
        with _with_threepio(), _with_cadence(None):
            old = NeodroidRobot("10.42.0.1", 9090, 15.0).details()
        self.assertEqual((client["cadence"], client["joint_target"]), ("client", "measured"))
        self.assertEqual((old["cadence"], old["joint_target"]), ("clock", "reconstructed"))

    def test_extracts_joint_velocity_and_target_when_present(self) -> None:
        with _with_threepio(_FakeThreepioWithTargets):
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            observation = robot.reset()
        np.testing.assert_allclose(observation.joint_velocity, np.full(7, 0.25, dtype=np.float32))
        np.testing.assert_allclose(observation.joint_target, np.full(7, 0.5, dtype=np.float32))


if __name__ == "__main__":
    unittest.main()
