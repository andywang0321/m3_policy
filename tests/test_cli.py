"""Tests for the shared command-line surface."""

import unittest

from m3_policy.cli import parse_args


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


if __name__ == "__main__":
    unittest.main()
