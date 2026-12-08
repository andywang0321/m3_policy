"""Tests for the action-replay tool: parsing, ordering, and partial traces."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from m3_policy import replay
from tests.support import FakeRobot

ACTION_COLUMNS = [f"action_{index}" for index in range(8)]


def _write_csv(path: Path, rows) -> None:
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["step"] + ACTION_COLUMNS)
        for step, action in rows:
            writer.writerow([step] + list(action))


class TestReadActions(unittest.TestCase):
    def test_preserves_order_and_exact_values(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            _write_csv(path, [(0, [2.0] * 7 + [0.6]), (7, [-2.0] * 7 + [-1.0])])
            actions = replay.read_actions(path)
        self.assertEqual([item.step for item in actions], [0, 7])
        self.assertEqual(actions[0].action[0], 2.0)
        self.assertEqual(actions[0].action[-1], 0.6)
        self.assertEqual(actions[1].action[1], -2.0)

    def test_rejects_a_missing_action_column(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            path.write_text("step,action_0\n0,0.0\n")
            with self.assertRaises(ValueError):
                replay.read_actions(path)


class TestRunReplay(unittest.TestCase):
    def test_resets_once_and_replays_exact_actions(self) -> None:
        robot = FakeRobot()
        actions = (
            replay.ReplayAction(0, tuple([2.0] * 7 + [0.6])),
            replay.ReplayAction(1, tuple([-2.0] * 7 + [-1.0])),
        )
        result = replay.run_replay(robot, actions)
        self.assertIsNone(result.error)
        self.assertEqual(robot.resets, 1)
        self.assertEqual(len(robot.actions), 2)
        self.assertEqual(robot.actions[0][0], 2.0)
        self.assertEqual(robot.actions[1][0], -2.0)
        self.assertEqual(result.steps[0].action[-1], 0.6)

    def test_records_the_pre_action_observation(self) -> None:
        robot = FakeRobot()
        actions = tuple(replay.ReplayAction(index, tuple([0.0] * 8)) for index in range(3))
        result = replay.run_replay(robot, actions)
        positions = [step.joint_position[0] for step in result.steps]
        for observed, expected in zip(positions, [0.0, 0.1, 0.2]):
            self.assertAlmostEqual(observed, expected)

    def test_partial_trace_on_expected_failure(self) -> None:
        robot = FakeRobot(error_at_step=2)
        actions = (
            replay.ReplayAction(0, tuple([0.1] * 8)),
            replay.ReplayAction(1, tuple([0.2] * 8)),
            replay.ReplayAction(2, tuple([0.3] * 8)),
        )
        result = replay.run_replay(robot, actions)
        self.assertIn("RuntimeError: injected station failure", result.error or "")
        self.assertEqual(len(result.steps), 2)


class TestMain(unittest.TestCase):
    def test_both_stack_flags_select_the_adapter_through_a_fake_factory(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            _write_csv(path, [(0, [0.0] * 8), (1, [0.1] * 8)])
            for stack in ("official", "neodroid"):
                seen = []
                out = Path(directory) / stack
                code = replay.main(
                    ["--stack", stack, "--steps", str(path), "--out", str(out)],
                    factory=_factory(seen),
                )
                self.assertEqual(code, 0)
                self.assertEqual(seen, [stack])
                run_dirs = list(out.glob(f"replay-{stack}-*"))
                self.assertEqual(len(run_dirs), 1)
                self.assertTrue((run_dirs[0] / "replay.json").exists())
                self.assertTrue((run_dirs[0] / "replay_steps.csv").exists())

    def test_partial_trace_is_written_and_exit_code_is_nonzero(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            _write_csv(path, [(0, [0.0] * 8), (1, [0.1] * 8), (2, [0.2] * 8)])
            out = Path(directory) / "runs"

            def factory(stack_arg, args):
                return FakeRobot(error_at_step=2)

            code = replay.main(
                ["--stack", "neodroid", "--steps", str(path), "--out", str(out)],
                factory=factory,
            )
            self.assertEqual(code, 1)
            run_dir = list(out.glob("replay-neodroid-*"))[0]
            payload = json.loads((run_dir / "replay.json").read_text())
            self.assertEqual(payload["n_steps"], 2)
            self.assertIn("injected station failure", payload["error"])
            with (run_dir / "replay_steps.csv").open() as stream:
                rows = list(csv.reader(stream))
            self.assertEqual(len(rows), 3)

    def test_max_steps_truncates_the_sequence(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            _write_csv(path, [(0, [0.0] * 8), (1, [0.1] * 8), (2, [0.2] * 8)])
            robot = FakeRobot()

            def factory(stack_arg, args):
                return robot

            code = replay.main(
                [
                    "--stack",
                    "official",
                    "--steps",
                    str(path),
                    "--out",
                    str(Path(directory) / "runs"),
                    "--max-steps",
                    "2",
                ],
                factory=factory,
            )
            self.assertEqual(code, 0)
            self.assertEqual(len(robot.actions), 2)


if __name__ == "__main__":
    unittest.main()


def _factory(seen):
    def factory(stack_arg, args):
        seen.append(stack_arg)
        return FakeRobot()

    return factory
