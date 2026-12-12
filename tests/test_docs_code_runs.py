"""Every Python block on the tutorial, how-to and explanation pages runs, and prints exactly the output shown under it.

    uv run --project . --group dev pytest tests/test_docs_code_runs.py -q

A page is one script: its ```python blocks run in order in one namespace (so a tutorial builds up step by step), each
from a fresh temporary directory. A block followed by a ```text block must print exactly that text. A block that only
shows a shape (it imports a driver package that is not installed here) is marked `<!-- not run: why -->` on the line
above it; a fence with attributes (`title=`, snippets of the real source) is never run.

WHY (Zach, 2026-12-11: "build out the docs properly"; the brief: "every code block must actually run; paste real
output"): pasted output goes stale the first time a message or a default changes; this keeps the docs honest the way
tests/test_readme.py keeps the README's quick start honest.
"""

from __future__ import annotations

import contextlib
import io
import re
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
PAGES = sorted([*(ROOT / "docs" / "tutorial").glob("*.md"), *(ROOT / "docs" / "how-to").glob("*.md"),
                *(ROOT / "docs" / "explanation").glob("*.md")])
BLOCK = re.compile(r"(?P<mark><!-- not run:[^>]*-->\s*\n)?^```python\n(?P<code>.*?)^```\n"
                   r"(?:\s*^```text\n(?P<shown>.*?)^```\n)?", re.S | re.M)


def blocks(page: Path) -> list[tuple[str, str | None]]:
    return [(m["code"], m["shown"]) for m in BLOCK.finditer(page.read_text(encoding="utf-8")) if not m["mark"]]


@pytest.mark.parametrize("page", [p for p in PAGES if blocks(p)], ids=lambda p: f"{p.parent.name}/{p.name}")
def test_page_runs_and_prints_what_it_shows(page, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    # WHY a real module in sys.modules: a page's dataclasses and protocols resolve their annotations through it
    module = types.ModuleType(f"docs_{page.parent.name}_{page.stem.replace('-', '_')}")
    monkeypatch.setitem(sys.modules, module.__name__, module)
    namespace = module.__dict__
    for number, (code, shown) in enumerate(blocks(page), start=1):
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed):
            exec(compile(code, f"{page.relative_to(ROOT)} block {number}", "exec"), namespace)
        if shown is not None:
            assert printed.getvalue() == shown, f"{page.name} block {number} printed something else than it shows"


def test_the_runner_finds_the_tutorial():
    assert len(blocks(ROOT / "docs" / "tutorial" / "first-servo.md")) >= 5
