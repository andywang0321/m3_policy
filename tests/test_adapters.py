"""Offline adapter tests with fake ``droid`` and ``threepio`` modules."""

import sys
import types
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from m3_policy.neodroid import NeodroidRobot
from m3_policy.official import OfficialRobot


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
        self.camera_reader = _FakeCameraReader()

    def reset(self) -> None:
        self.resets += 1

    def get_observation(self) -> dict:
        observation = _images()
        observation["robot_state"] = {"joint_positions": [0.1] * 7, "gripper_position": 0.3}
        return observation

    def step(self, action) -> None:
        self.actions.append(np.asarray(action))


class _FakeThreepioRobot:
    def __init__(self, host: str, port: int, rate: float) -> None:
        self.host = host
        self.port = port
        self.rate = rate
        self.actions = []
        self.manifest = SimpleNamespace(station="droid", api_version="1.0", rate_hz=15.0)
        self._warnings = ["late_action"]

    def reset(self) -> dict:
        return self._observation()

    def step(self, action) -> dict:
        self.actions.append(np.asarray(action))
        return self._observation()

    @property
    def last_warnings(self):
        return list(self._warnings)

    def close(self) -> None:
        return

    def _observation(self) -> dict:
        return {
            "observation/wrist_image_left": np.zeros((180, 320, 3), dtype=np.uint8),
            "observation/exterior_image_1_left": np.zeros((180, 320, 3), dtype=np.uint8),
            "observation/joint_position": np.zeros((7,), dtype=np.float32),
            "observation/gripper_position": np.array([0.4], dtype=np.float32),
        }


class TestOfficialAdapter(unittest.TestCase):
    def test_builds_robot_env_and_converts_bgr_to_rgb(self) -> None:
        fake_droid = types.ModuleType("droid")
        fake_robot_env = types.ModuleType("droid.robot_env")
        fake_robot_env.RobotEnv = _FakeDroidEnv
        with mock.patch.dict(sys.modules, {"droid": fake_droid, "droid.robot_env": fake_robot_env}):
            robot = OfficialRobot()
            self.assertEqual(robot._env.kwargs["action_space"], "joint_velocity")
            self.assertEqual(robot._env.kwargs["gripper_action_space"], "position")
            self.assertFalse(robot._env.kwargs["do_reset"])
            observation = robot.reset()
        self.assertEqual(observation.wrist_image[0, 0].tolist(), [30, 20, 10])
        self.assertEqual(observation.joint_position.shape, (7,))
        self.assertAlmostEqual(observation.gripper_position, 0.3)

    def test_step_owns_the_15_hz_pacing(self) -> None:
        fake_droid = types.ModuleType("droid")
        fake_robot_env = types.ModuleType("droid.robot_env")
        fake_robot_env.RobotEnv = _FakeDroidEnv
        with mock.patch.dict(sys.modules, {"droid": fake_droid, "droid.robot_env": fake_robot_env}):
            robot = OfficialRobot()
            with mock.patch("m3_policy.official.time.monotonic", return_value=0.02), mock.patch(
                "m3_policy.official.time.sleep"
            ) as sleep:
                robot.step(np.zeros(8, dtype=np.float32), cycle_started_s=0.0)
        sleep.assert_called_once()
        self.assertAlmostEqual(sleep.call_args.args[0], 1.0 / 15.0 - 0.02, places=6)


class TestNeodroidAdapter(unittest.TestCase):
    def test_maps_the_station_keys(self) -> None:
        fake_threepio = types.ModuleType("threepio")
        fake_threepio.Robot = _FakeThreepioRobot
        with mock.patch.dict(sys.modules, {"threepio": fake_threepio}):
            robot = NeodroidRobot("10.42.0.1", 9090, 15.0)
            observation = robot.reset()
            robot.step(np.zeros(8, dtype=np.float64), cycle_started_s=0.0)
            warnings = robot.drain_warnings()
            details = robot.details()
        self.assertAlmostEqual(observation.gripper_position, 0.4)
        self.assertEqual(observation.joint_position.shape, (7,))
        self.assertEqual(warnings, ["late_action"])
        self.assertEqual(details["station"], "droid")
        self.assertEqual(details["control_rate_hz"], "15")


if __name__ == "__main__":
    unittest.main()
