"""Architecture tests: file/function budgets, import boundaries, Python 3.8 syntax."""

import ast
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src" / "m3_policy"
DROID_REMOTE = ROOT / "droid_remote"
BB8 = ROOT / "bb8"
TESTS = ROOT / "tests"
MAX_FILE_LINES = 300
MAX_FUNCTION_LINES = 30
MAX_FUNCTION_PARAMS = 4
SHARED = {
    "__init__",
    "__main__",
    "chunk",
    "cli",
    "manifest",
    "neodroid",
    "official",
    "policy",
    "preflight",
    "replay",
    "runner",
    "transforms",
    "types",
    "versions",
}


def _python_files() -> list[Path]:
    files = list(SRC.rglob("*.py")) + list(DROID_REMOTE.rglob("*.py")) + list(BB8.rglob("*.py"))
    files += list(TESTS.rglob("*.py"))
    return sorted(path for path in files if "__pycache__" not in path.parts)


def _public_functions(path: Path) -> list[ast.FunctionDef]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return [node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and not node.name.startswith("_")]


def _imported_modules(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            names.add(node.module.split(".")[0])
    return names


class TestBudgets(unittest.TestCase):
    def test_files_stay_within_300_lines(self) -> None:
        for path in _python_files():
            lines = len(path.read_text(encoding="utf-8").splitlines())
            self.assertLessEqual(lines, MAX_FILE_LINES, f"{path.relative_to(ROOT)} has {lines} lines")

    def test_public_functions_stay_within_budget(self) -> None:
        for path in _python_files():
            for node in _public_functions(path):
                size = node.end_lineno - node.lineno + 1 if node.end_lineno else 0
                self.assertLessEqual(size, MAX_FUNCTION_LINES, f"{path.name}:{node.name} has {size} lines")
                parameters = len(node.args.args) - (1 if node.args.args and node.args.args[0].arg == "self" else 0)
                self.assertLessEqual(parameters, MAX_FUNCTION_PARAMS, f"{path.name}:{node.name} params")


class TestBoundaries(unittest.TestCase):
    def test_robot_sdks_are_imported_only_in_their_adapters(self) -> None:
        for path in SRC.glob("*.py"):
            imports = _imported_modules(path)
            if path.stem != "official":
                self.assertNotIn("droid", imports, f"{path.name} imports droid")
            if path.stem != "neodroid":
                self.assertNotIn("threepio", imports, f"{path.name} imports threepio")

    def test_openpi_client_is_shared_only_by_policy_transforms_and_preflight(self) -> None:
        allowed = {"policy", "transforms", "preflight"}
        for path in SRC.glob("*.py"):
            if path.stem not in allowed:
                self.assertNotIn("openpi_client", _imported_modules(path), f"{path.name} imports openpi_client")

    def test_no_video_or_dataframe_dependencies(self) -> None:
        for path in _python_files():
            imports = _imported_modules(path)
            for banned in ("pandas", "moviepy", "PIL", "pillow"):
                self.assertNotIn(banned, imports, f"{path.relative_to(ROOT)} imports {banned}")

    def test_old_implementation_is_gone(self) -> None:
        for name in ("actions.py", "observation.py", "records.py", "report.py", "video.py"):
            self.assertFalse((SRC / name).exists(), f"{name} should not exist")

    def test_importing_the_cli_does_not_import_the_robot_sdks(self) -> None:
        import m3_policy.cli  # noqa: F401

        self.assertNotIn("threepio", sys.modules)
        self.assertNotIn("droid", sys.modules)


class TestPython38Syntax(unittest.TestCase):
    def test_shared_modules_parse_with_python38_grammar(self) -> None:
        for path in sorted(SRC.glob("*.py")):
            if path.stem in SHARED:
                ast.parse(path.read_text(encoding="utf-8"), filename=str(path), feature_version=(3, 7))
        for path in DROID_REMOTE.glob("*.py"):
            ast.parse(path.read_text(encoding="utf-8"), filename=str(path), feature_version=(3, 7))


if __name__ == "__main__":
    unittest.main()
