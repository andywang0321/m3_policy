"""Console formatting for one trial record and the run summary.

Formatting is separated from the CLI so the composition root stays mostly
wiring, and so the strings can be changed without touching the control flow.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from .records import EpisodeRecord

PrintFn = Callable[[str], None]


def print_record(print_fn: PrintFn, record: EpisodeRecord) -> None:
    outcome = "success" if record.success else f"failure ({record.failure_reason or 'unspecified'})"
    latency = "-" if record.policy_latency_p50_ms is None else f"{record.policy_latency_p50_ms:.0f}ms"
    warnings = ",".join(f"{code}:{count}" for code, count in sorted(record.warnings.items())) or "none"
    print_fn(
        f"  {outcome} | steps={record.steps} duration={record.duration_s:.1f}s "
        f"latency_p50={latency} warnings={warnings}"
    )


def print_summary(print_fn: PrintFn, summary: dict[str, Any]) -> None:
    print_fn(
        f"summary: {summary['stack']} {summary['successes']}/{summary['trials']} successes "
        f"({summary['success_rate']:.0%}), {summary['aborted']} aborted"
    )
    mean_duration = summary["mean_duration_s"]
    if mean_duration is not None:
        print_fn(f"  mean duration={mean_duration:.1f}s warnings={summary['warnings']}")
