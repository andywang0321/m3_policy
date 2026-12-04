"""Tests for the optional JPEG frame recorder."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from m3_policy.observation import ObservationError
from m3_policy.video import FrameRecorder, FrameRecordingRobot, combined_frame
from tests.support import FakeClock, FakeRobot, make_observation


class TestCombinedFrame(unittest.TestCase):
    def test_exterior_is_left_of_wrist(self) -> None:
        observation = make_observation()
        observation["observation/exterior_image_1_left"][..., 0] = 255
        observation["observation/wrist_image_left"][..., 1] = 255
        frame = combined_frame(observation)
        self.assertEqual(frame.shape, (180, 640, 3))
        self.assertEqual(int(frame[:, :320, 0].max()), 255)
        self.assertEqual(int(frame[:, 320:, 0].max()), 0)
        self.assertEqual(int(frame[:, :320, 1].max()), 0)
        self.assertEqual(int(frame[:, 320:, 1].max()), 255)

    def test_missing_or_malformed_image_is_an_observation_error(self) -> None:
        observation = make_observation()
        del observation["observation/wrist_image_left"]
        with self.assertRaises(ObservationError):
            combined_frame(observation)
        observation["observation/wrist_image_left"] = np.zeros((180, 320), dtype=np.uint8)
        with self.assertRaises(ObservationError):
            combined_frame(observation)


class TestFrameRecorder(unittest.TestCase):
    def test_throttles_to_the_interval_and_writes_valid_jpegs(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            recorder = FrameRecorder(directory, interval_s=0.1, clock=FakeClock(step_s=0.05))
            written = [recorder.capture(make_observation()) for _ in range(4)]
            self.assertEqual(written, [True, False, True, False])
            self.assertEqual(recorder.frames_written, 2)
            paths = sorted(Path(directory).glob("*.jpg"))
            self.assertEqual(len(paths), 2)
            with Image.open(paths[0]) as image:
                self.assertEqual(image.size, (640, 180))

    def test_rejects_a_non_positive_interval(self) -> None:
        with self.assertRaises(ValueError):
            FrameRecorder("unused", interval_s=0.0)

    def test_directory_is_created_lazily(self) -> None:
        with tempfile.TemporaryDirectory() as parent:
            directory = Path(parent) / "trial_001"
            recorder = FrameRecorder(directory, clock=FakeClock(step_s=1.0))
            self.assertFalse(directory.exists())
            recorder.capture(make_observation())
            self.assertTrue(directory.is_dir())


class TestFrameRecordingRobot(unittest.TestCase):
    def test_delegates_and_captures_on_reset_and_step(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            recorder = FrameRecorder(directory, clock=FakeClock(step_s=1.0))
            fake = FakeRobot(warnings=["late_action"])
            robot = FrameRecordingRobot(fake, recorder)
            with robot as entered:
                self.assertIs(entered, robot)
                observation = robot.reset()
                robot.step(np.zeros(8))
                self.assertEqual(robot.spec()["achieved_rate_hz"], 15.0)
                self.assertEqual(robot.last_warnings, ["late_action"])
            self.assertEqual(observation["observation/joint_position"].shape, (7,))
            self.assertEqual(recorder.frames_written, 2)
            self.assertTrue(fake.closed)


if __name__ == "__main__":
    unittest.main()
