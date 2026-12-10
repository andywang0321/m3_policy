"""Run one pi0.5-DROID rollout on the neodroid stack at a chosen control rate.

The command period is ``1 / rate`` seconds: ``--rate 15`` gives 66.7 ms (the
trained DROID cadence), ``--rate 11.25`` gives 88.8 ms (the lab's old official
reference cadence). The station must be client-paced
(``[server] cadence = "client"`` in ``artoo.toml``), otherwise its fixed 15 Hz
grid clamps the period. The achieved interval is in ``steps.csv`` as
``hold_prev_ms``; the requested rate is in ``run.json`` as ``control_hz``.

Run on `chopper`, where the venv has the manually installed ``threepio``:

    .venv/bin/python pi05-infer.py --prompt "pick up the tomato" --rate 15

or without re-syncing the project environment:

    uv run --no-sync pi05-infer.py --prompt "pick up the tomato" --rate 11.25

Plain ``uv run`` re-syncs the project and removes ``neodroid-threepio``
(runbook §3.6), so it cannot import ``threepio``.
"""

from __future__ import annotations

import sys
from typing import List, Optional

from m3_policy.neodroid import main as neodroid_main

DEFAULT_RATE_HZ = 15.0


def main(argv: Optional[List[str]] = None) -> int:
    """Run one neodroid rollout; default the output to a rate-specific directory."""
    args = list(sys.argv[1:] if argv is None else argv)
    rate = _rate_from(args)
    if "--out" not in args and not any(arg.startswith("--out=") for arg in args):
        args += ["--out", f"runs/rate-{rate:g}"]
    if not any(arg in ("-h", "--help") for arg in args):
        print(f"pi05-infer: rate={rate:g} Hz ({1000.0 / rate:.1f} ms per command)", flush=True)
    return neodroid_main(args)


def _rate_from(argv: List[str]) -> float:
    """Read the requested rate for the default output directory; the CLI validates it."""
    for index, arg in enumerate(argv):
        if arg in ("--rate", "--robot-rate") and index + 1 < len(argv):
            return _positive(argv[index + 1])
        if arg.startswith(("--rate=", "--robot-rate=")):
            return _positive(arg.split("=", 1)[1])
    return DEFAULT_RATE_HZ


def _positive(value: str) -> float:
    try:
        rate = float(value)
    except ValueError:
        return DEFAULT_RATE_HZ
    return rate if rate > 0.0 else DEFAULT_RATE_HZ


if __name__ == "__main__":
    raise SystemExit(main())
