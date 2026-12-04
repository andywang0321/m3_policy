"""End-to-end CLI tests driven through the ``main(argv, deps=...)`` seam."""

from __future__ import annotations

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr
from dataclasses import replace
from datetime import datetime
from pathlib import Path

import numpy as np

from m3_policy.cli import CliDeps, RunConfig, _default_policy, main, parse_args
from m3_policy.policy import FakePolicy, PolicyPort, PolicyUnavailable
from tests.support import ChunkPolicy, FakeClock, FakeRobot, make_chunk


class ScriptedInput:
    """Feed prompt answers in order and remember what was asked."""

    def __init__(self, answers: list[str]) -> None:
        self.answers = list(answers)
        self.prompts: list[str] = []

    def __call__(self, prompt: str) -> str:
        self.prompts.append(prompt)
        if not self.answers:
            raise EOFError
        return self.answers.pop(0)


class Harness:
    def __init__(self, robot: FakeRobot, policy: PolicyPort, answers: list[str]) -> None:
        self.robot = robot
        self.policy = policy
        self.input = ScriptedInput(answers)
        self.printed: list[str] = []
        self.robot_calls: list[tuple[str, int]] = []
        self.clock = FakeClock(step_s=0.001)
        self.deps = CliDeps(
            robot_factory=self._robot_factory,
            policy_factory=lambda config: self.policy,
            input_fn=self.input,
            print_fn=self.printed.append,
            clock=self.clock,
            monotonic=FakeClock(step_s=1.0),
            now=lambda: datetime(2026, 12, 4, 1, 2, 3),
        )

    def _robot_factory(self, host: str, port: int) -> FakeRobot:
        self.robot_calls.append((host, port))
        return self.robot


def read_jsonl(path: Path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]


class TestBaseArguments(unittest.TestCase):
    def test_defaults_match_the_frozen_cli_contract(self) -> None:
        config = parse_args(["--prompt", "pick up the cube"])
        self.assertEqual(config.robot_host, "127.0.0.1")
        self.assertEqual(config.robot_port, 50051)
        self.assertEqual(config.policy_host, "10.42.0.2")
        self.assertEqual(config.policy_port, 8000)
        self.assertEqual(config.open_loop_horizon, 8)
        self.assertEqual(config.max_steps, 600)
        self.assertEqual(config.trials, 10)
        self.assertEqual(config.out, Path("runs/neodroid"))
        self.assertIsNone(config.video_dir)
        self.assertFalse(config.fake_policy)
        self.assertFalse(config.yes)

    def test_invalid_positive_integers_are_rejected(self) -> None:
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parse_args(["--prompt", "pick", "--trials", "0"])

    def test_all_contract_flags_are_accepted(self) -> None:
        argv = ["--prompt", "pick", "--policy-host", "10.0.0.9", "--policy-port", "8001"]
        argv += ["--open-loop-horizon", "10", "--video-dir", "videos/other", "--fake-policy"]
        config = parse_args([*argv, "--yes"])
        self.assertEqual((config.policy_host, config.policy_port), ("10.0.0.9", 8001))
        self.assertEqual(config.open_loop_horizon, 10)
        self.assertEqual(config.video_dir, Path("videos/other"))
        self.assertTrue(config.fake_policy)
        self.assertTrue(config.yes)


class TestFakePolicySelection(unittest.TestCase):
    def test_fake_flag_skips_openpi_imports(self) -> None:
        policy = _default_policy(RunConfig(prompt="pick", fake_policy=True))
        self.assertIsInstance(policy, FakePolicy)
        self.assertNotIn("openpi_client", sys.modules)


class TestSession(unittest.TestCase):
    def run_cli(self, harness: Harness, arguments: list[str]) -> int:
        return main(["--yes", "--prompt", "pick up the cube"] + arguments, deps=harness.deps)

    def test_two_trials_write_jsonl_rows_and_a_summary(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(warnings=["late_action"]), FakePolicy(), ["y", "", "n", "gripper slipped"])
            code = self.run_cli(harness, ["--trials", "2", "--max-steps", "3", "--out", str(out)])
            self.assertEqual(code, 0)
            rows = read_jsonl(out / "episodes.jsonl")
            self.assertEqual(len(rows), 2)
            self.assertEqual([row["trial"] for row in rows], [1, 2])
            self.assertEqual(rows[0]["stack"], "neodroid")
            self.assertEqual(rows[0]["prompt"], "pick up the cube")
            self.assertTrue(rows[0]["success"])
            self.assertFalse(rows[1]["success"])
            self.assertEqual(rows[1]["failure_reason"], "gripper slipped")
            self.assertEqual(rows[0]["steps"], 3)
            self.assertEqual(rows[0]["station_rate_hz"], 15.0)
            self.assertEqual(rows[0]["warnings"], {"late_action": 1})
            summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["trials"], 2)
            self.assertEqual(summary["successes"], 1)
            self.assertEqual(summary["failure_reasons"], {"gripper slipped": 1})
            self.assertEqual(summary["generated_at"], "2026-12-04T01:02:03")
            self.assertEqual(harness.robot_calls, [("127.0.0.1", 50051)])
            self.assertTrue(any("wrote" in line for line in harness.printed))

    def test_safety_confirmation_is_required_without_yes(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(), FakePolicy(), ["no"])
            code = main(["--prompt", "pick", "--trials", "1", "--out", str(out)], deps=harness.deps)
            self.assertEqual(code, 1)
            self.assertEqual(harness.robot_calls, [])
            self.assertFalse((out / "episodes.jsonl").exists())
            self.assertTrue(any("Type 'yes'" in prompt for prompt in harness.input.prompts))

    def test_scene_reset_pause_between_trials(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(), FakePolicy(), ["y", "", "y"])
            code = main(
                ["--yes", "--prompt", "pick", "--trials", "2", "--max-steps", "2", "--out", str(out)],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            scene_prompts = [prompt for prompt in harness.input.prompts if prompt.strip() == ">"]
            self.assertEqual(len(scene_prompts), 1, "only the second trial waits for a scene reset")

    def test_station_error_is_recorded_as_an_aborted_trial_and_stops(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(error_at_step=2), FakePolicy(), [])
            code = main(
                ["--yes", "--prompt", "pick", "--trials", "3", "--max-steps", "5", "--out", str(out)],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            rows = read_jsonl(out / "episodes.jsonl")
            self.assertEqual(len(rows), 1)
            self.assertTrue(rows[0]["aborted"])
            self.assertIn("Disconnected", str(rows[0]["abort_reason"]))

    def test_keyboard_interrupt_is_recorded_and_stops_cleanly(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(interrupt_at_step=2), FakePolicy(), [])
            code = main(
                ["--yes", "--prompt", "pick", "--trials", "2", "--max-steps", "5", "--out", str(out)],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            rows = read_jsonl(out / "episodes.jsonl")
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["abort_reason"], "interrupted")
            self.assertTrue(any("Interrupted" in line for line in harness.printed))

    def test_video_frames_are_saved_per_trial(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            videos = Path(directory) / "videos"
            harness = Harness(FakeRobot(), FakePolicy(), ["y"])
            code = main(
                [
                    "--yes",
                    "--prompt",
                    "pick",
                    "--trials",
                    "1",
                    "--max-steps",
                    "3",
                    "--out",
                    str(out),
                    "--video-dir",
                    str(videos),
                ],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            rows = read_jsonl(out / "episodes.jsonl")
            self.assertEqual(rows[0]["video_path"], str(videos / "trial_001"))
            frames = sorted((videos / "trial_001").glob("*.jpg"))
            self.assertEqual(len(frames), 4, "one frame on reset plus one per step")

    def test_policy_unavailable_returns_two(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(), FakePolicy(), [])
            harness.deps = CliDeps(
                robot_factory=harness.deps.robot_factory,
                policy_factory=lambda config: _raise_unavailable(),
                input_fn=harness.deps.input_fn,
                print_fn=harness.deps.print_fn,
                clock=harness.deps.clock,
                monotonic=harness.deps.monotonic,
                now=harness.deps.now,
            )
            code = main(["--yes", "--prompt", "pick", "--trials", "1", "--out", str(out)], deps=harness.deps)
            self.assertEqual(code, 2)
            self.assertTrue(any("policy unavailable" in line for line in harness.printed))

    def test_fake_policy_flag_selects_the_fake_policy(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(), FakePolicy(), ["y"])
            harness.deps = replace(harness.deps, policy_factory=_default_policy)
            code = main(
                ["--yes", "--fake-policy", "--prompt", "pick", "--trials", "1", "--max-steps", "2", "--out", str(out)],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            rows = read_jsonl(out / "episodes.jsonl")
            self.assertEqual(rows[0]["steps"], 2)
            self.assertNotIn("openpi_client", sys.modules)

    def test_custom_chunk_policy_actions_reach_the_station(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "run"
            harness = Harness(FakeRobot(), ChunkPolicy([make_chunk(value=0.1)]), ["y"])
            code = main(
                ["--yes", "--prompt", "pick", "--trials", "1", "--max-steps", "2", "--out", str(out)],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            self.assertEqual(len(harness.robot.actions), 2)
            np.testing.assert_allclose(harness.robot.actions[0][:7], [0.1] * 7)

    def test_output_directory_is_created(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / "nested" / "run"
            harness = Harness(FakeRobot(), FakePolicy(), ["y"])
            code = main(
                ["--yes", "--prompt", "pick", "--trials", "1", "--max-steps", "2", "--out", str(out)],
                deps=harness.deps,
            )
            self.assertEqual(code, 0)
            self.assertTrue((out / "summary.json").exists())


def _raise_unavailable() -> PolicyPort:
    raise PolicyUnavailable("openpi-client is not installed")


if __name__ == "__main__":
    unittest.main()
