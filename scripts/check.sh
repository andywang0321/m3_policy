#!/usr/bin/env bash
# The proving command for m3_policy: lint, types, and the offline unit suite.
set -euo pipefail
cd "$(dirname "$0")/.."

uv sync --group dev
uv run ruff check .
uv run ruff format --check .
uv run ty check src
uv run python -m unittest discover -s tests -t .
