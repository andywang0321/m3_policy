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


def _step(step: int = 0) -> StepRecord:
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
    )


class TestRunManifest(unittest.TestCase):
    def test_write_and_read(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            run_dir = new_run_dir(Path(directory), "official", "20260101T000000Z")
            manifest = build_manifest(
                RunSpec("official", "pick", 8, 600, "2026-01-01T00:00:00+00:00"),
                {"checkpoint": "pi05_droid"},
                {"stack": "official"},
                {"git": "abc123"},
            )
            path = write_run_manifest(run_dir, manifest)
            payload = json.loads(path.read_text())
            self.assertEqual(payload["stack"], "official")
            self.assertEqual(payload["open_loop_horizon"], 8)
            self.assertEqual(payload["policy"]["checkpoint"], "pi05_droid")
            self.assertEqual(payload["versions"]["git"], "abc123")


class TestStepsCsv(unittest.TestCase):
    def test_header_and_row(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = write_steps_csv(Path(directory), [_step(0), _step(1)])
            with path.open(newline="") as stream:
                rows = list(csv.reader(stream))
        self.assertEqual(rows[0][:5], ["step", "t_wall_s", "inferred", "policy_infer_ms", "step_ms"])
        self.assertEqual(len(rows[0]), 22)
        self.assertEqual(rows[1][0], "0")
        self.assertEqual(rows[1][2], "1")
        self.assertEqual(len(rows[1]), 22)
        self.assertEqual(rows[2][2], "0")
        self.assertEqual(rows[1][-1], "late_action")

    def test_episode_result_is_written(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = write_episode_result(Path(directory), EpisodeResult((), 1.5, "boom"))
            payload = json.loads(path.read_text())
        self.assertEqual(payload, {"n_steps": 0, "duration_s": 1.5, "error": "boom"})


if __name__ == "__main__":
    unittest.main()
