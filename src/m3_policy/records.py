"""The JSONL episode record and the run summary, as pure functions."""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from typing import Any

from .runner import EpisodeResult

STACK_LABEL = "neodroid"


@dataclass(frozen=True)
class TrialSpec:
    trial: int
    prompt: str
    station_rate_hz: float | None
    video_path: str | None = None


@dataclass(frozen=True)
class HumanVerdict:
    success: bool
    failure_reason: str | None = None


@dataclass(frozen=True)
class EpisodeRecord:
    trial: int
    timestamp: str
    stack: str
    prompt: str
    success: bool
    failure_reason: str | None
    steps: int
    duration_s: float
    station_rate_hz: float | None
    policy_latency_p50_ms: float | None
    policy_latency_p95_ms: float | None
    warnings: dict[str, int]
    aborted: bool
    abort_reason: str | None
    video_path: str | None


def percentile(values: Sequence[float], fraction: float) -> float | None:
    """Linear-interpolated percentile of ``values`` in ``0..1``; ``None`` when empty."""
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def make_record(spec: TrialSpec, verdict: HumanVerdict, result: EpisodeResult, timestamp: str) -> EpisodeRecord:
    latencies = result.policy_latency_ms
    return EpisodeRecord(
        trial=spec.trial,
        timestamp=timestamp,
        stack=STACK_LABEL,
        prompt=spec.prompt,
        success=verdict.success,
        failure_reason=verdict.failure_reason,
        steps=result.steps,
        duration_s=result.duration_s,
        station_rate_hz=spec.station_rate_hz,
        policy_latency_p50_ms=percentile(latencies, 0.5),
        policy_latency_p95_ms=percentile(latencies, 0.95),
        warnings=dict(Counter(result.warnings)),
        aborted=result.aborted,
        abort_reason=result.abort_reason,
        video_path=spec.video_path,
    )


def record_to_dict(record: EpisodeRecord) -> dict[str, Any]:
    return asdict(record)


def summarize(records: Sequence[EpisodeRecord]) -> dict[str, Any]:
    """Aggregate one run's records into the summary JSON payload."""
    count = len(records)
    successes = sum(1 for record in records if record.success)
    warnings: Counter[str] = Counter()
    for record in records:
        warnings.update(record.warnings)
    reasons = Counter(record.failure_reason for record in records if record.failure_reason is not None)
    p50 = [record.policy_latency_p50_ms for record in records if record.policy_latency_p50_ms is not None]
    p95 = [record.policy_latency_p95_ms for record in records if record.policy_latency_p95_ms is not None]
    rates = [record.station_rate_hz for record in records if record.station_rate_hz is not None]
    return {
        "stack": STACK_LABEL,
        "trials": count,
        "successes": successes,
        "success_rate": successes / count if count else 0.0,
        "aborted": sum(1 for record in records if record.aborted),
        "mean_steps": _mean([float(record.steps) for record in records]),
        "mean_duration_s": _mean([record.duration_s for record in records]),
        "mean_station_rate_hz": _mean(rates),
        "policy_latency_p50_ms": _mean(p50),
        "policy_latency_p95_ms": _mean(p95),
        "warnings": dict(warnings),
        "failure_reasons": dict(reasons),
    }


def _mean(values: Sequence[float]) -> float | None:
    return sum(values) / len(values) if values else None
