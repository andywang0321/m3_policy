"""Tests for the shared command-line surface."""

import contextlib
import io
import unittest

from m3_policy.cli import _episode_config, parse_args


class TestRateArguments(unittest.TestCase):
    def test_rate_flag_sets_the_control_rate(self) -> None:
        args = parse_args("test", ["--prompt", "pick", "--rate", "11.25"])
        self.assertEqual(args.rate, 11.25)

    def test_robot_rate_is_an_alias(self) -> None:
        args = parse_args("test", ["--prompt", "pick", "--robot-rate", "12.5"])
        self.assertEqual(args.rate, 12.5)

    def test_default_rate_is_fifteen_hertz(self) -> None:
        args = parse_args("test", ["--prompt", "pick"])
        self.assertEqual(args.rate, 15.0)


class TestChunkLoopArguments(unittest.TestCase):
    def test_defaults_are_openpis_receding_horizon(self) -> None:
        config = _episode_config(parse_args("test", ["--prompt", "pick"]))
        self.assertEqual(config.loop, "rh")
        self.assertEqual(config.open_loop_horizon, 8)
        self.assertFalse(config.ensembling)

    def test_loop_execute_steps_and_ensembling_reach_the_episode_config(self) -> None:
        args = parse_args(
            "test",
            ["--prompt", "pick", "--loop", "rtc", "--execute-steps", "4", "--ensembling"],
        )
        config = _episode_config(args)
        self.assertEqual(config.loop, "rtc")
        self.assertEqual(config.open_loop_horizon, 4)
        self.assertTrue(config.ensembling)

    def test_open_loop_horizon_alias_still_sets_the_execute_steps(self) -> None:
        args = parse_args("test", ["--prompt", "pick", "--open-loop-horizon", "5"])
        self.assertEqual(args.execute_steps, 5)
        self.assertEqual(_episode_config(args).open_loop_horizon, 5)

    def test_rejects_an_unknown_loop(self) -> None:
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            parse_args("test", ["--prompt", "pick", "--loop", "async"])

    def test_rejects_zero_execute_steps_through_the_episode_config(self) -> None:
        args = parse_args("test", ["--prompt", "pick", "--execute-steps", "0"])
        with self.assertRaises(ValueError):
            _episode_config(args)


if __name__ == "__main__":
    unittest.main()
