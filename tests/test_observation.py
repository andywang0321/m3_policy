"""Tests for the observation -> policy request adapter."""

from __future__ import annotations

import unittest

import numpy as np

from m3_policy.observation import ObservationError, build_policy_request, resize_with_pad
from tests.support import IMAGE_HEIGHT, IMAGE_WIDTH, make_observation

TARGET = 224


def solid_image(height: int, width: int, color: tuple[int, int, int]) -> np.ndarray:
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[...] = color
    return image


class TestResizeWithPad(unittest.TestCase):
    def test_wide_image_becomes_square_and_padded_top_and_bottom(self) -> None:
        resized = resize_with_pad(solid_image(180, 320, (255, 255, 255)), TARGET, TARGET)
        self.assertEqual(resized.shape, (TARGET, TARGET, 3))
        self.assertEqual(resized.dtype, np.uint8)
        self.assertTrue(np.all(resized[0] == 0), "top padding must be zero")
        self.assertTrue(np.all(resized[-1] == 0), "bottom padding must be zero")
        self.assertTrue(np.all(resized[TARGET // 2] == 255), "centre must keep the image")

    def test_tall_image_pads_left_and_right(self) -> None:
        resized = resize_with_pad(solid_image(320, 180, (255, 255, 255)), TARGET, TARGET)
        self.assertTrue(np.all(resized[:, 0] == 0), "left padding must be zero")
        self.assertTrue(np.all(resized[:, -1] == 0), "right padding must be zero")
        self.assertTrue(np.all(resized[:, TARGET // 2] == 255))

    def test_same_size_image_is_unchanged(self) -> None:
        image = np.random.default_rng(0).integers(0, 256, (TARGET, TARGET, 3), dtype=np.uint8)
        np.testing.assert_array_equal(resize_with_pad(image, TARGET, TARGET), image)

    def test_no_channel_flip_for_a_red_image(self) -> None:
        resized = resize_with_pad(solid_image(IMAGE_HEIGHT, IMAGE_WIDTH, (255, 0, 0)), TARGET, TARGET)
        np.testing.assert_array_equal(resized[TARGET // 2, TARGET // 2], [255, 0, 0])
        self.assertEqual(int(resized[..., 1].max()), 0)
        self.assertEqual(int(resized[..., 2].max()), 0)

    def test_rejects_non_uint8_or_non_rgb_images(self) -> None:
        with self.assertRaises(ObservationError):
            resize_with_pad(np.zeros((180, 320, 3), dtype=np.float32), TARGET, TARGET)
        with self.assertRaises(ObservationError):
            resize_with_pad(np.zeros((180, 320), dtype=np.uint8), TARGET, TARGET)
        with self.assertRaises(ObservationError):
            resize_with_pad("not an image", TARGET, TARGET)  # type: ignore[arg-type]


class TestBuildPolicyRequest(unittest.TestCase):
    def test_request_has_exactly_the_openpi_keys_and_prompt(self) -> None:
        request = build_policy_request(make_observation(), "pick up the cube")
        self.assertEqual(
            set(request),
            {
                "observation/exterior_image_1_left",
                "observation/wrist_image_left",
                "observation/joint_position",
                "observation/gripper_position",
                "prompt",
            },
        )
        self.assertEqual(request["prompt"], "pick up the cube")

    def test_request_images_are_224_rgb_uint8(self) -> None:
        request = build_policy_request(make_observation(), "pick")
        for key in ("observation/exterior_image_1_left", "observation/wrist_image_left"):
            self.assertEqual(request[key].shape, (TARGET, TARGET, 3))
            self.assertEqual(request[key].dtype, np.uint8)

    def test_request_preserves_state_arrays_and_drops_diagnostics(self) -> None:
        observation = make_observation()
        request = build_policy_request(observation, "pick")
        np.testing.assert_array_equal(request["observation/joint_position"], observation["observation/joint_position"])
        np.testing.assert_array_equal(
            request["observation/gripper_position"], observation["observation/gripper_position"]
        )
        self.assertNotIn("neodroid/tick", request)
        self.assertNotIn("neodroid/dt_ns", request)

    def test_missing_policy_key_is_an_observation_error(self) -> None:
        observation = make_observation()
        del observation["observation/wrist_image_left"]
        with self.assertRaises(ObservationError):
            build_policy_request(observation, "pick")

    def test_bad_image_in_observation_is_an_observation_error(self) -> None:
        observation = make_observation()
        observation["observation/wrist_image_left"] = np.zeros((180, 320), dtype=np.uint8)
        with self.assertRaises(ObservationError):
            build_policy_request(observation, "pick")


if __name__ == "__main__":
    unittest.main()
