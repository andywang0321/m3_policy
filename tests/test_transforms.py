"""Tests for the shared openpi request/action transforms."""

import unittest

import numpy as np

from m3_policy.transforms import build_policy_request, postprocess_action, validate_chunk
from tests.support import make_chunk, make_observation


class TestBuildPolicyRequest(unittest.TestCase):
    def test_builds_the_openpi_droid_request(self) -> None:
        request = build_policy_request(make_observation(), "pick up the block")
        self.assertEqual(request["prompt"], "pick up the block")
        self.assertEqual(request["observation/exterior_image_1_left"].shape, (224, 224, 3))
        self.assertEqual(request["observation/wrist_image_left"].shape, (224, 224, 3))
        self.assertEqual(request["observation/exterior_image_1_left"].dtype, np.uint8)
        self.assertEqual(request["observation/joint_position"].shape, (7,))
        self.assertEqual(request["observation/joint_position"].dtype, np.float32)
        self.assertEqual(request["observation/gripper_position"].shape, (1,))

    def test_rejects_an_empty_prompt(self) -> None:
        with self.assertRaises(ValueError):
            build_policy_request(make_observation(), "  ")


class TestValidateChunk(unittest.TestCase):
    def test_accepts_pi05_and_pi0_chunk_lengths(self) -> None:
        self.assertEqual(validate_chunk({"actions": make_chunk(15)}, 8).shape, (8, 8))
        self.assertEqual(validate_chunk({"actions": make_chunk(10)}, 8).shape, (8, 8))
        self.assertEqual(validate_chunk(make_chunk(15), 8).shape, (8, 8))

    def test_full_keeps_the_whole_chunk(self) -> None:
        self.assertEqual(validate_chunk({"actions": make_chunk(15)}, 8, full=True).shape, (15, 8))
        self.assertEqual(validate_chunk(make_chunk(10), 8, full=True).shape, (10, 8))

    def test_rejects_bad_chunks(self) -> None:
        for bad in (make_chunk(7, 0.0, 0.0), make_chunk(15)[:, :7], np.zeros((1,)), np.full((15, 8), np.nan)):
            with self.assertRaises(ValueError):
                validate_chunk({"actions": bad}, 8)
        # The execute window is still enforced when the full chunk is kept.
        with self.assertRaises(ValueError):
            validate_chunk({"actions": make_chunk(7)}, 8, full=True)


class TestPostprocessAction(unittest.TestCase):
    def test_binarizes_gripper_and_clips(self) -> None:
        action = postprocess_action(np.array([2.0, -2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.6]))
        self.assertEqual(action.shape, (8,))
        self.assertEqual(action[0], 1.0)
        self.assertEqual(action[1], -1.0)
        self.assertEqual(action[-1], 1.0)

    def test_binarizes_a_low_gripper_to_zero(self) -> None:
        action = postprocess_action(np.array([0.0] * 7 + [0.4]))
        self.assertEqual(action[-1], 0.0)

    def test_rejects_a_bad_shape(self) -> None:
        with self.assertRaises(ValueError):
            postprocess_action(np.zeros((7,)))


if __name__ == "__main__":
    unittest.main()
