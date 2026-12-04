"""Tests for DROID action postprocessing."""

from __future__ import annotations

import unittest

import numpy as np

from m3_policy.actions import ActionError, postprocess_action


def action_with_gripper(value: float) -> np.ndarray:
    action = np.zeros(8, dtype=np.float64)
    action[7] = value
    return action


class TestBinarization(unittest.TestCase):
    def test_threshold_is_strictly_greater_than_one_half(self) -> None:
        for value, expected in ((0.49, 0.0), (0.5, 0.0), (0.51, 1.0)):
            with self.subTest(gripper=value):
                self.assertEqual(float(postprocess_action(action_with_gripper(value))[7]), expected)

    def test_binarization_happens_before_clipping(self) -> None:
        self.assertEqual(float(postprocess_action(action_with_gripper(3.0))[7]), 1.0)


class TestClipping(unittest.TestCase):
    def test_joint_components_are_clipped_to_the_unit_interval(self) -> None:
        action = np.array([2.0, -0.5, 0.0, -2.0, 0.25, 1.0, -1.0, 0.0])
        processed = postprocess_action(action)
        np.testing.assert_allclose(processed[:7], [1.0, -0.5, 0.0, -1.0, 0.25, 1.0, -1.0])


class TestValidation(unittest.TestCase):
    def test_wrong_shapes_are_rejected_with_the_expected_size(self) -> None:
        for bad in (np.zeros(7), np.zeros((2, 8)), np.zeros((8, 1)), np.zeros(9), 0.0):
            with self.subTest(shape=np.shape(bad)), self.assertRaises(ActionError):
                postprocess_action(bad)

    def test_non_finite_values_are_rejected(self) -> None:
        for bad in (np.nan, np.inf, -np.inf):
            with self.subTest(value=bad):
                action = action_with_gripper(0.0)
                action[0] = bad
                with self.assertRaises(ActionError):
                    postprocess_action(action)

    def test_non_numeric_input_is_rejected(self) -> None:
        with self.assertRaises(ActionError):
            postprocess_action("not an action")

    def test_input_is_not_mutated_and_output_is_float64(self) -> None:
        action = action_with_gripper(0.9)
        processed = postprocess_action(action)
        self.assertEqual(action[7], 0.9)
        self.assertEqual(processed.dtype, np.float64)
        self.assertEqual(processed.shape, (8,))

    def test_sequences_are_accepted(self) -> None:
        processed = postprocess_action([0.0] * 7 + [0.9])
        self.assertIsInstance(processed, np.ndarray)
        self.assertEqual(float(processed[7]), 1.0)


if __name__ == "__main__":
    unittest.main()
