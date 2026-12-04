"""Tests for the JSONL record and the run summary."""

from __future__ import annotations

import json
import unittest

import numpy as np

from m3_policy.records import (
    STACK_LABEL,
    EpisodeRecord,
    HumanVerdict,
    TrialSpec,
    make_record,
    percentile,
    record_to_dict,
    summarize,
)
from m3_policy.runner import EpisodeResult


def _result(
    steps: int = 3,
    latencies: tuple[float, ...] = (10.0, 20.0, 30.0),
    warnings: tuple[str, ...] = (),
    aborted: bool = False,
    duration_s: float = 1.5,
) -> EpisodeResult:
    return EpisodeResult(
        steps=steps,
        actions=tuple(np.zeros(8) for _ in range(steps)),
        policy_latency_ms=latencies,
        step_latency_ms=(1.0,),
        warnings=warnings,
        aborted=aborted,
        abort_reason="interrupted" if aborted else None,
        duration_s=duration_s,
    )


def _record(
    trial: int = 1,
    success: bool = True,
    warnings: dict[str, int] | None = None,
    aborted: bool = False,
    duration_s: float = 10.0,
) -> EpisodeRecord:
    return EpisodeRecord(
        trial=trial,
        timestamp="2026-12-04T00:00:00",
        stack=STACK_LABEL,
        prompt="pick",
        success=success,
        failure_reason=None if success else "slipped",
        steps=100,
        duration_s=duration_s,
        station_rate_hz=15.0,
        policy_latency_p50_ms=200.0,
        policy_latency_p95_ms=300.0,
        warnings=warnings or {},
        aborted=aborted,
        abort_reason="interrupted" if aborted else None,
        video_path=None,
    )


class TestPercentile(unittest.TestCase):
    def test_known_values_and_bounds(self) -> None:
        values = [10.0, 20.0, 30.0]
        self.assertAlmostEqual(percentile(values, 0.5) or 0.0, 20.0)
        self.assertAlmostEqual(percentile(values, 0.95) or 0.0, 29.0)
        self.assertAlmostEqual(percentile(values, 0.0) or 0.0, 10.0)
        self.assertAlmostEqual(percentile(values, 1.0) or 0.0, 30.0)

    def test_single_value_and_empty(self) -> None:
        self.assertEqual(percentile([7.0], 0.95), 7.0)
        self.assertIsNone(percentile([], 0.5))


class TestMakeRecord(unittest.TestCase):
    def test_fields_come_from_the_result_and_verdict(self) -> None:
        spec = TrialSpec(trial=2, prompt="pick cube", station_rate_hz=15.0, video_path="videos/trial_002")
        verdict = HumanVerdict(success=False, failure_reason="gripper slipped")
        episode = make_record(spec, verdict, _result(warnings=("late_action", "late_action")), "2026-12-04T00:00:00")
        self.assertEqual(episode.trial, 2)
        self.assertEqual(episode.stack, STACK_LABEL)
        self.assertEqual(episode.prompt, "pick cube")
        self.assertFalse(episode.success)
        self.assertEqual(episode.failure_reason, "gripper slipped")
        self.assertEqual(episode.warnings, {"late_action": 2})
        self.assertAlmostEqual(episode.policy_latency_p50_ms or 0.0, 20.0)
        self.assertEqual(episode.video_path, "videos/trial_002")
        self.assertFalse(episode.aborted)

    def test_abort_is_visible_on_the_record(self) -> None:
        spec = TrialSpec(trial=1, prompt="pick", station_rate_hz=None)
        episode = make_record(
            spec, HumanVerdict(success=False, failure_reason="interrupted"), _result(aborted=True), "t"
        )
        self.assertTrue(episode.aborted)
        self.assertEqual(episode.abort_reason, "interrupted")
        self.assertIsNone(episode.station_rate_hz)

    def test_record_is_json_serializable(self) -> None:
        encoded = json.dumps(record_to_dict(_record()), sort_keys=True)
        self.assertIn('"stack": "neodroid"', encoded)
        self.assertIn('"success": true', encoded)


class TestSummarize(unittest.TestCase):
    def test_counts_successes_aborts_warnings_and_reasons(self) -> None:
        records = [
            _record(trial=1, success=True, warnings={"late_action": 1}),
            _record(trial=2, success=True),
            _record(trial=3, success=False, warnings={"late_action": 2, "station_fault": 1}, aborted=True),
        ]
        summary = summarize(records)
        self.assertEqual(summary["trials"], 3)
        self.assertEqual(summary["successes"], 2)
        self.assertAlmostEqual(summary["success_rate"], 2 / 3)
        self.assertEqual(summary["aborted"], 1)
        self.assertEqual(summary["warnings"], {"late_action": 3, "station_fault": 1})
        self.assertEqual(summary["failure_reasons"], {"slipped": 1})
        self.assertAlmostEqual(summary["mean_station_rate_hz"] or 0.0, 15.0)
        self.assertAlmostEqual(summary["mean_duration_s"] or 0.0, 10.0)

    def test_empty_run_is_well_defined(self) -> None:
        summary = summarize([])
        self.assertEqual(summary["trials"], 0)
        self.assertEqual(summary["success_rate"], 0.0)
        self.assertIsNone(summary["mean_steps"])
        self.assertEqual(summary["warnings"], {})


if __name__ == "__main__":
    unittest.main()
