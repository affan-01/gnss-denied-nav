"""NFR-4: the estimation and control path must never see ground truth.

Statically scans every .py file in the protected packages and fails if it
imports the Webots Supervisor, the logger/eval code (which do hold ground
truth), or mentions a ground-truth identifier.
"""

import ast
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src" / "gdn"

# Packages on the "flight" side of the boundary.
PROTECTED = ["sensors", "vo", "mapmatch", "estimator", "guidance", "control"]

FORBIDDEN_MODULES = ("gdn.logger", "eval")
FORBIDDEN_NAMES = {"Supervisor", "getFromDef", "getSelf"}
FORBIDDEN_SUBSTRINGS = ("ground_truth", "groundtruth")


def _protected_files() -> list[Path]:
    return sorted(p for pkg in PROTECTED for p in (SRC / pkg).rglob("*.py"))


def _violations(path: Path) -> list[str]:
    source = path.read_text(encoding="utf-8")
    tree = ast.parse(source, filename=str(path))
    found: list[str] = []

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            mods = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            mods = [node.module or ""]
            found += [f"imports {a.name}" for a in node.names if a.name in FORBIDDEN_NAMES]
        else:
            mods = []
        for m in mods:
            if any(m == f or m.startswith(f + ".") for f in FORBIDDEN_MODULES):
                found.append(f"imports {m}")

        if isinstance(node, ast.Name) and node.id in FORBIDDEN_NAMES:
            found.append(f"uses {node.id}")
        if isinstance(node, ast.Attribute) and node.attr in FORBIDDEN_NAMES:
            found.append(f"uses .{node.attr}")

    lowered = source.lower()
    found += [f"mentions {s!r}" for s in FORBIDDEN_SUBSTRINGS if s in lowered]
    return found


@pytest.mark.parametrize("path", _protected_files(), ids=lambda p: str(p.relative_to(SRC)))
def test_no_ground_truth_access(path: Path) -> None:
    assert not _violations(path), f"{path}: {_violations(path)}"


def test_detector_catches_a_leak(tmp_path: Path) -> None:
    bad = tmp_path / "bad.py"
    bad.write_text("from controller import Supervisor\nx = sup.getFromDef('DRONE')\n")
    assert len(_violations(bad)) >= 2
