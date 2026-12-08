"""Version and commit reporting shared by the runner and preflight."""

from __future__ import annotations

import importlib.metadata
import platform
import subprocess
import sys
from pathlib import Path
from typing import Dict

PACKAGES = ("m3-policy", "numpy", "openpi-client", "neodroid-threepio")


def package_versions() -> Dict[str, str]:
    """Installed versions of the packages that affect a rollout."""
    versions = {"python": platform.python_version(), "platform": platform.platform()}
    for name in PACKAGES:
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            continue
    versions["executable"] = sys.executable
    return versions


def git_commit(repo_root: Path) -> str:
    """The short HEAD of ``repo_root``, or a readable reason it is unavailable."""
    try:
        result = subprocess.run(
            ["git", "-C", str(repo_root), "rev-parse", "--short", "HEAD"],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        return f"unavailable: {exc}"
    if result.returncode != 0:
        return "unavailable: not a git checkout"
    return result.stdout.strip()


def version_report(repo_root: Path) -> Dict[str, str]:
    """Everything the run manifest and preflight print about provenance."""
    versions = package_versions()
    versions["git"] = git_commit(repo_root)
    return versions
