"""Tests for the run manifest and per-step CSV."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from m3_policy.manifest import (
    RunSpec,
    build_manifest,
    new_run_dir,
    write_episode_result,
    write_run_manifest,
    write_steps_csv,
)
from m3_policy.types import EpisodeResult, StepRecord

OLD_HEADER = (
    ["step", "t_wall_s", "inferred", "policy_infer_ms", "step_ms"]
    + [f"action_{index}" for index in range(8)]
    + [f"joint_{index}" for index in range(7)]
    + ["gripper_position", "warnings"]
)
NEW_HEADER = (
    ["t_apply_s", "hold_prev_ms"]
    + [f"joint_velocity_{index}" for index in range(7)]
    + [f"joint_target_{index}" for index in range(7)]
)


def _step(step: int = 0, instrumented: bool = True) -> StepRecord:
    if instrumented:
        return StepRecord(
            step=step,
            t_wall_s=0.5,
            inferred=step % 2 == 0,
            policy_infer_ms=12.5,
            step_ms=70.0,
            action=tuple([0.1] * 8),
            joint_position=tuple([0.2] * 7),
            gripper_position=0.5,
            warnings=("late_action",),
            t_apply_s=0.6,
            hold_prev_ms=66.7,
            joint_velocity=tuple([0.25] * 7),
            joint_target=tuple([0.5] * 7),
        )
    return StepRecord(
        step=step,
        t_wall_s=0.5,
        inferred=False,
        policy_infer_ms=12.5,
        step_ms=70.0,
        action=tuple([0.1] * 8),
        joint_position=tuple([0.2] * 7),
        gripper_position=0.5,
        warnings=("late_action",),
    )


def _read_rows(steps) -> list:
    with tempfile.TemporaryDirectory() as directory:
        path = write_steps_csv(Path(directory), steps)
        with path.open(newline="") as stream:
            return list(csv.reader(stream))


class TestRunManifest(unittest.TestCase):
    def test_write_and_read(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            run_dir = new_run_dir(Path(directory), "official", "20260101T000000Z")
            manifest = build_manifest(
                RunSpec("official", "pick", 8, 600, "2026-01-01T00:00:00+00:00", 11.25, loop="rtc", ensembling=True),
                {"checkpoint": "pi05_droid"},
                {"stack": "official"},
                {"git": "abc123"},
            )
            path = write_run_manifest(run_dir, manifest)
            payload = json.loads(path.read_text())
            self.assertEqual(payload["stack"], "official")
            self.assertEqual(payload["open_loop_horizon"], 8)
            self.assertEqual(payload["execute_steps"], 8)
            self.assertEqual(payload["loop"], "rtc")
            self.assertTrue(payload["ensembling"])
            self.assertEqual(payload["control_hz"], 11.25)
            self.assertEqual(payload["policy"]["checkpoint"], "pi05_droid")
            self.assertEqual(payload["versions"]["git"], "abc123")

    def test_defaults_record_receding_horizon_without_ensembling(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            run_dir = new_run_dir(Path(directory), "neodroid", "20260101T000000Z")
            manifest = build_manifest(
                RunSpec("neodroid", "pick", 4, 10, "2026-01-01T00:00:00+00:00"),
                {},
                {"stack": "neodroid"},
                {},
            )
            payload = json.loads(write_run_manifest(run_dir, manifest).read_text())
            self.assertEqual(payload["loop"], "rh")
            self.assertFalse(payload["ensembling"])
            self.assertEqual(payload["execute_steps"], 4)


class TestStepsCsv(unittest.TestCase):
    def test_old_columns_keep_their_order(self) -> None:
        rows = _read_rows([_step(0), _step(1)])
        self.assertEqual(rows[0][: len(OLD_HEADER)], OLD_HEADER)
        self.assertEqual(rows[1][0], "0")
        self.assertEqual(rows[1][2], "1")
        self.assertEqual(rows[2][2], "0")
        self.assertEqual(rows[1][21], "late_action")

    def test_new_columns_are_appended_after_warnings(self) -> None:
        rows = _read_rows([_step(0)])
        header = rows[0]
        self.assertEqual(header[len(OLD_HEADER) :], NEW_HEADER)
        self.assertEqual(len(header), 38)
        self.assertEqual(len(rows[1]), 38)

    def test_instrumented_row_values(self) -> None:
        row = _read_rows([_step(0)])[1]
        self.assertEqual(row[22:24], ["0.600000", "66.700000"])
        self.assertEqual(row[24:31], ["0.250000"] * 7)
        self.assertEqual(row[31:38], ["0.500000"] * 7)

    def test_uninstrumented_row_writes_nan_and_hold_default(self) -> None:
        row = _read_rows([_step(0, instrumented=False)])[1]
        self.assertEqual(row[22], "nan")
        self.assertEqual(row[23], "-1.000000")
        self.assertEqual(row[24:31], ["nan"] * 7)
        self.assertEqual(row[31:38], ["nan"] * 7)

    def test_episode_result_is_written(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = write_episode_result(Path(directory), EpisodeResult((), 1.5, "boom"))
            payload = json.loads(path.read_text())
        self.assertEqual(payload, {"n_steps": 0, "duration_s": 1.5, "error": "boom"})


if __name__ == "__main__":
    unittest.main()
