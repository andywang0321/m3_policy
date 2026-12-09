"""Tests for the action-replay tool: parsing, pacing, targets, and partial traces."""

import contextlib
import csv
import io
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from m3_policy import replay
from tests.support import FakeClock, FakeRobot, FakeSleep, make_observation

ACTION_COLUMNS = [f"action_{index}" for index in range(8)]
JOINT_COLUMNS = [f"joint_{index}" for index in range(7)]


def _write_csv(path, rows) -> None:
    """The old layout: step + action columns, no instrumentation."""
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["step"] + ACTION_COLUMNS)
        writer.writerows([step] + list(action) for step, action in rows)


def _write_logged_csv(path, rows) -> None:
    """The instrumented layout; ``rows`` are (step, action, joint, t_wall_s, infer_ms)."""
    header = ["step"] + ACTION_COLUMNS + JOINT_COLUMNS + ["t_wall_s", "policy_infer_ms"]
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        for step, action, joint, t_wall_s, infer_ms in rows:
            writer.writerow([step] + list(action) + list(joint) + [t_wall_s, infer_ms])


def _rows(t_walls, infer=0.0, *, action=(0.0,) * 8):
    overruns = infer if isinstance(infer, list) else [infer] * len(t_walls)
    return [(index, list(action), [0.0] * 7, t_wall, overruns[index]) for index, t_wall in enumerate(t_walls)]


def _logged(path, rows):
    _write_logged_csv(path, rows)
    return replay.read_actions(path)


def _zero_actions(count):
    return tuple(replay.ReplayAction(index, tuple([0.0] * 8)) for index in range(count))


def _run(actions, clock, *, pace="source", hold_ms=66.667):
    sleeper = FakeSleep(clock)
    result = replay.run_replay(FakeRobot(), actions, clock=clock, sleep=sleeper, pace=pace, hold_ms=hold_ms)
    return result, sleeper


def _close(test, actual, expected, places=7) -> None:
    test.assertEqual(len(actual), len(expected))
    for value, wanted in zip(actual, expected):
        test.assertAlmostEqual(value, wanted, places=places)


def _main(directory, rows, *flags, robot=None, logged=True):
    path = Path(directory) / "steps.csv"
    (_write_logged_csv if logged else _write_csv)(path, rows)
    robot = robot or FakeRobot()
    out = Path(directory) / "runs"
    command = ["--stack", "neodroid", "--steps", str(path), "--out", str(out), *flags]
    code = replay.main(command, factory=lambda *_: robot)
    run_dir = next(out.glob("replay-neodroid-*"))
    payload = json.loads((run_dir / "replay.json").read_text())
    with (run_dir / "replay_steps.csv").open() as stream:
        header = next(csv.reader(stream))
    return code, payload, robot, header


class TestReadActions(unittest.TestCase):
    def test_parses_timing_and_tolerates_an_old_csv(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            timed = Path(directory) / "timed.csv"
            _write_logged_csv(timed, _rows([0.0, 0.0888], [0.0, 8.8], action=(2.0,) * 7 + (0.6,)))
            old = Path(directory) / "old.csv"
            _write_csv(old, [(0, [1.0] * 8)])
            timed_actions = replay.read_actions(timed)
            old_actions = replay.read_actions(old)
        self.assertEqual([item.step for item in timed_actions], [0, 1])
        self.assertEqual(timed_actions[0].action, (2.0,) * 7 + (0.6,))
        self.assertEqual(timed_actions[1].joint_position, (0.0,) * 7)
        self.assertEqual((timed_actions[1].t_wall_s, timed_actions[1].policy_infer_ms), (0.0888, 8.8))
        self.assertIsNone(old_actions[0].t_wall_s)
        self.assertEqual((old_actions[0].policy_infer_ms, old_actions[0].joint_position), (None, None))

    def test_rejects_a_csv_that_is_missing_an_action_column(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            path.write_text("step,action_0\n0,0.0\n")
            with self.assertRaises(ValueError):
                replay.read_actions(path)


class TestSourcePacing(unittest.TestCase):
    def test_source_holds_come_from_t_wall_plus_inference(self) -> None:
        rows = _rows([0.0, 0.08, 0.2288, 0.2576], [0.0, 8.8, 8.8, 8.8])
        with tempfile.TemporaryDirectory() as directory:
            actions = _logged(Path(directory) / "steps.csv", rows)
        result, sleeper = _run(actions, FakeClock())
        self.assertEqual(result.pace, "source")
        _close(self, sleeper.requests, [0.0888, 0.1488, 0.0288])
        _close(self, result.source_holds_ms, [88.8, 148.8, 28.8])
        self.assertEqual(result.steps[0].hold_prev_ms, -1.0)
        _close(self, [step.hold_prev_ms for step in result.steps[1:]], [88.8, 148.8, 28.8])

    def test_missing_timing_warns_once_and_falls_back_to_fixed(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            _write_csv(path, [(index, [0.0] * 8) for index in range(3)])
            actions = replay.read_actions(path)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            result, sleeper = _run(actions, FakeClock(), hold_ms=40.0)
        lines = [line for line in out.getvalue().splitlines() if line.strip()]
        self.assertEqual(
            (len(lines), "fixed" in lines[0], result.pace, result.source_holds_ms), (1, True, "fixed", None)
        )
        _close(self, sleeper.requests, [0.040, 0.040])

    def test_absurd_source_holds_are_clipped_and_announced(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            actions = _logged(Path(directory) / "steps.csv", _rows([0.0, 0.0005, 0.7005]))
        result, sleeper = _run(actions, FakeClock())
        self.assertTrue(result.source_holds_clipped)
        _close(self, sleeper.requests, [0.001, 0.5])
        _close(self, result.source_holds_ms, [1.0, 500.0])


class TestFixedPacing(unittest.TestCase):
    def test_fixed_pace_holds_apply_to_apply_and_first_apply_is_immediate(self) -> None:
        clock = FakeClock()
        sleeper = FakeSleep(clock)
        result = replay.run_replay(
            FakeRobot(), _zero_actions(3), clock=clock, sleep=sleeper, pace="fixed", hold_ms=40.0
        )
        applied = [step.t_apply_s for step in result.steps]
        self.assertEqual(applied[0], 0.0)
        _close(self, [later - earlier for earlier, later in zip(applied, applied[1:])], [0.040, 0.040])
        self.assertEqual(result.steps[0].hold_prev_ms, -1.0)
        _close(self, [step.hold_prev_ms for step in result.steps[1:]], [40.0, 40.0])
        _close(self, sleeper.requests, [0.040, 0.040])
        self.assertEqual((result.pace, result.source_holds_ms), ("fixed", None))

    def test_an_overrunning_step_never_sleeps_a_negative_hold(self) -> None:
        clock = FakeClock()
        sleeper = FakeSleep(clock)
        robot = FakeRobot(clock=clock, step_duration_s=0.1)
        result = replay.run_replay(robot, _zero_actions(2), clock=clock, sleep=sleeper, pace="fixed", hold_ms=40.0)
        self.assertEqual(sleeper.requests, [])
        self.assertAlmostEqual(result.steps[1].hold_prev_ms, 100.0)


class TestTrackTarget(unittest.TestCase):
    def test_sends_the_absolute_target_velocity_and_keeps_the_gripper(self) -> None:
        # row 0: q_src = 0, v = [1, 0.5, 0...] -> q_d_ref = [0.2, 0.1, 0...], q_obs = 0.1
        # row 1: q_obs = 0.5, so the sent velocity clips to -1 and the target becomes 0.3
        sources = (
            replay.ReplayAction(0, (1.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.3), joint_position=(0.0,) * 7),
            replay.ReplayAction(1, tuple([1.0] * 7 + [0.7]), joint_position=(0.0,) * 7),
        )
        robot = FakeRobot(observations=[make_observation(seed=1), make_observation(seed=5)])
        result = replay.run_replay(robot, sources, track_target=True)
        np.testing.assert_allclose(robot.actions[0][:7], [0.5, 0.0, -0.5, -0.5, -0.5, -0.5, -0.5], atol=1e-6)
        self.assertEqual(robot.actions[0][7], 0.3)
        np.testing.assert_allclose(result.steps[0].joint_target, [0.2, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0], atol=1e-6)
        np.testing.assert_allclose(robot.actions[1][:7], [-1.0] * 7, atol=1e-6)
        self.assertEqual(robot.actions[1][7], 0.7)
        np.testing.assert_allclose(result.steps[1].joint_target, [0.3] * 7, atol=1e-6)

    def test_track_target_needs_source_joint_columns(self) -> None:
        result = replay.run_replay(FakeRobot(), _zero_actions(1), track_target=True)
        self.assertIn("joint_0", result.error or "")


class TestRelativeReplay(unittest.TestCase):
    def test_sends_source_actions_verbatim_and_records_the_droid_target(self) -> None:
        observation = make_observation(seed=0, joint_velocity=np.full(7, 0.25))
        robot = FakeRobot(observations=[observation])
        actions = (replay.ReplayAction(0, tuple([2.0] * 7 + [0.6])), replay.ReplayAction(1, tuple([-1.0] * 7 + [-0.5])))
        result = replay.run_replay(robot, actions)
        np.testing.assert_array_equal(robot.actions[0], [2.0] * 7 + [0.6])
        np.testing.assert_array_equal(robot.actions[1], [-1.0] * 7 + [-0.5])
        self.assertAlmostEqual(result.steps[0].joint_target[0], 0.2)  # 0.0 + 0.2 * 2/2
        self.assertAlmostEqual(result.steps[1].joint_target[0], -0.1)  # 0.1 + 0.2 * -1
        self.assertEqual(result.steps[0].joint_velocity, (0.25,) * 7)


class TestTargetLag(unittest.TestCase):
    def test_target_is_not_taken_from_the_next_observation(self) -> None:
        observations = [
            make_observation(seed=0, joint_target=np.full(7, 9.0)),
            make_observation(seed=3, joint_target=np.full(7, 8.0)),
        ]
        actions = (replay.ReplayAction(0, tuple([1.0] * 7 + [0.0])), replay.ReplayAction(1, tuple([1.0] * 7 + [0.0])))
        result = replay.run_replay(FakeRobot(observations=observations), actions)
        np.testing.assert_allclose(result.steps[0].joint_target, [0.2] * 7, atol=1e-6)
        np.testing.assert_allclose(result.steps[1].joint_target, [0.5] * 7, atol=1e-6)


class TestRunReplay(unittest.TestCase):
    def test_resets_once_and_records_the_pre_action_observation(self) -> None:
        robot = FakeRobot()
        actions = (replay.ReplayAction(0, tuple([2.0] * 7 + [0.6])), replay.ReplayAction(1, tuple([-2.0] * 7 + [-1.0])))
        result = replay.run_replay(robot, actions)
        self.assertEqual((result.error, robot.resets, len(robot.actions)), (None, 1, 2))
        _close(self, [step.joint_position[0] for step in result.steps], [0.0, 0.1])

    def test_partial_trace_on_expected_failure(self) -> None:
        result = replay.run_replay(FakeRobot(error_at_step=2), _zero_actions(3))
        self.assertIn("RuntimeError: injected station failure", result.error or "")
        self.assertEqual(len(result.steps), 1)


class TestMain(unittest.TestCase):
    def test_old_invocation_selects_the_adapter_and_keeps_the_trace(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "steps.csv"
            _write_csv(path, [(0, [0.0] * 8), (1, [0.1] * 8)])
            for stack in ("official", "neodroid"):
                seen = []
                out = Path(directory) / stack
                code = replay.main(["--stack", stack, "--steps", str(path), "--out", str(out)], factory=_factory(seen))
                self.assertEqual((code, seen, len(list(out.glob(f"replay-{stack}-*")))), (0, [stack], 1))
            run_dir = next((Path(directory) / "neodroid").glob("replay-neodroid-*"))
            payload = json.loads((run_dir / "replay.json").read_text())
            with (run_dir / "replay_steps.csv").open() as stream:
                header = next(csv.reader(stream))
        self.assertEqual(payload["pace"], "fixed")
        self.assertEqual(payload["track_target"], False)
        self.assertAlmostEqual(payload["hold_ms"], 66.667)
        self.assertNotIn("source_holds_ms", payload)
        for column in ("t_apply_s", "hold_prev_ms", "joint_velocity_0", "joint_target_0"):
            self.assertIn(column, header)

    def test_source_pace_writes_hold_statistics(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            code, payload, _, _ = _main(directory, _rows([0.0, 0.100, 0.150]))
        self.assertEqual(code, 0)
        self.assertEqual(payload["pace"], "source")
        stats = payload["source_holds_ms"]
        _close(self, (stats["min"], stats["median"], stats["max"]), (50.0, 75.0, 100.0))
        self.assertFalse(payload["source_holds_clipped"])

    def test_clipped_holds_are_announced_in_replay_json(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            code, payload, _, _ = _main(directory, _rows([0.0, 0.0005, 0.7005]))
        self.assertEqual(code, 0)
        stats = payload["source_holds_ms"]
        self.assertEqual((payload["source_holds_clipped"], stats["min"], stats["max"]), (True, 1.0, 500.0))

    def test_track_target_flag_is_wired_through_the_command(self) -> None:
        robot = FakeRobot()
        with tempfile.TemporaryDirectory() as directory:
            code, payload, robot, _ = _main(
                directory, _rows([0.0, 0.066], action=(1.0,) * 8), "--track-target", robot=robot
            )
        self.assertEqual(code, 0)
        self.assertTrue(payload["track_target"])
        np.testing.assert_allclose(robot.actions[0][:7], [1.0] * 7, atol=1e-6)

    def test_partial_trace_is_written_and_exit_code_is_nonzero(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            code, payload, _, _ = _main(
                directory,
                [(0, [0.0] * 8), (1, [0.1] * 8), (2, [0.2] * 8)],
                logged=False,
                robot=FakeRobot(error_at_step=2),
            )
        self.assertEqual((code, payload["n_steps"]), (1, 1))
        self.assertIn("injected station failure", payload["error"])

    def test_max_steps_truncates_the_sequence(self) -> None:
        robot = FakeRobot()
        with tempfile.TemporaryDirectory() as directory:
            code, _, robot, _ = _main(
                directory, [(0, [0.0] * 8), (1, [0.1] * 8)], "--max-steps", "1", logged=False, robot=robot
            )
        self.assertEqual(code, 0)
        self.assertEqual(len(robot.actions), 1)


def _factory(seen):
    def factory(stack_arg, args):
        seen.append(stack_arg)
        return FakeRobot()

    return factory


if __name__ == "__main__":
    unittest.main()
