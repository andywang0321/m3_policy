"""Architecture tests: the budgets and boundaries this package claims.

A convention that is not a test is a suggestion. These tests scan the source
with ``ast`` so they do not import (or require) the optional openpi client.
"""

from __future__ import annotations

import ast
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src" / "m3_policy"
TESTS = ROOT / "tests"
MAX_FILE_LINES = 300
MAX_FUNCTION_LINES = 30
MAX_FUNCTION_PARAMS = 4

PURE_MODULES = {"observation", "actions", "records"}
IMPURE_IMPORTS = {"time", "random", "socket", "subprocess", "threading"}


def source_files() -> list[Path]:
    return sorted(path for path in SRC.glob("*.py") if "__pycache__" not in path.parts)


def all_python_files() -> list[Path]:
    files = list(SRC.glob("*.py")) + list(TESTS.glob("*.py"))
    return sorted(path for path in files if "__pycache__" not in path.parts)


def module_name(path: Path) -> str:
    return path.stem


def imported_names(path: Path, *, top_level_only: bool = False) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    nodes: list[ast.AST] = list(tree.body) if top_level_only else list(ast.walk(tree))
    names: set[str] = set()
    for node in nodes:
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            names.add(node.module.split(".")[0])
    return names


def public_functions(path: Path) -> list[ast.FunctionDef | ast.AsyncFunctionDef]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return [
        node
        for node in ast.walk(tree)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and not node.name.startswith("_")
    ]


class TestFileBudget(unittest.TestCase):
    def test_every_python_file_stays_within_300_lines(self) -> None:
        for path in all_python_files():
            lines = len(path.read_text(encoding="utf-8").splitlines())
            self.assertLessEqual(lines, MAX_FILE_LINES, f"{path.relative_to(ROOT)} has {lines} lines")


class TestFunctionBudget(unittest.TestCase):
    def test_public_functions_stay_within_30_lines_and_4_parameters(self) -> None:
        for path in all_python_files():
            for node in public_functions(path):
                self.assertIsNotNone(node.end_lineno)
                assert node.end_lineno is not None
                size = node.end_lineno - node.lineno + 1
                self.assertLessEqual(size, MAX_FUNCTION_LINES, f"{path.name}:{node.name} has {size} lines")
                parameters = len(node.args.args) - (1 if node.args.args and node.args.args[0].arg == "self" else 0)
                self.assertLessEqual(parameters, MAX_FUNCTION_PARAMS, f"{path.name}:{node.name} params")


class TestBoundaries(unittest.TestCase):
    def test_openpi_is_imported_only_inside_the_policy_adapter(self) -> None:
        for path in source_files():
            top_level = imported_names(path, top_level_only=True)
            if path.stem != "policy":
                self.assertNotIn("openpi_client", top_level, f"{path.name} imports openpi at module scope")

    def test_importing_the_package_does_not_import_openpi(self) -> None:
        import m3_policy.cli  # noqa: F401  (the composition root imports everything)
        import m3_policy.runner  # noqa: F401

        self.assertNotIn("openpi_client", sys.modules)

    def test_only_the_cli_constructs_the_station_client(self) -> None:
        importers = {path.name for path in source_files() if path.stem != "cli" and "Robot" in _imported_symbols(path)}
        self.assertEqual(importers, set())

    def test_pure_modules_do_not_read_clocks_or_sockets(self) -> None:
        for path in source_files():
            if path.stem not in PURE_MODULES:
                continue
            overlap = imported_names(path) & IMPURE_IMPORTS
            self.assertFalse(overlap, f"{path.name} imports {sorted(overlap)}")

    def test_threepio_is_the_only_external_robot_dependency(self) -> None:
        allowed = {
            "openpi_client",  # lazily, policy.py only
            "numpy",
            "PIL",
            "threepio",
            "neodroid_protocol",
        }
        for path in source_files():
            third_party = {
                name for name in imported_names(path) if name not in allowed and name not in sys.stdlib_module_names
            }
            self.assertFalse(third_party, f"{path.name} imports unexpected packages {sorted(third_party)}")


def _imported_symbols(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.Import):
            names.update(alias.name.split(".")[-1] for alias in node.names)
    return names


if __name__ == "__main__":
    unittest.main()
