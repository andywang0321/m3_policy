"""Entry point that names the two stack-specific runners."""

import sys


def main() -> int:
    """Explain the two entry points; the runners are stack-specific."""
    print(
        "run one of:\n"
        "  python -m m3_policy.official   # DROID NUC + DROID client container\n"
        "  python -m m3_policy.neodroid   # artoo + threepio\n"
        "  python -m m3_policy.preflight  # read-only service checks",
        file=sys.stderr,
    )
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
