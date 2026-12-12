"""The README's quick start is run, not trusted: it is the first thing anyone copies."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
README = ROOT / "README.md"
# WHY a docs page too (Zach, 2026-12-11, README card: "most of the stuff should be in the documentation"): the
# failing-driver block moved out of the README to the tutorial; it is still run and its output still checked.
CHECK_A_DRIVER = ROOT / "docs" / "tutorial" / "check-a-driver.md"


def _section(path: Path, marker: str) -> str:
    return path.read_text(encoding="utf-8").split(f"[start:{marker}]")[1].split(f"[end:{marker}]")[0]


def _quickstart() -> str:
    return _section(README, "quickstart")


def test_quickstart_runs(capsys):
    code = re.search(r"```python\n(.*?)```", _quickstart(), re.S).group(1)
    exec(compile(code, "README quick start", "exec"), {})
    assert capsys.readouterr().out.strip(), "the quick start should print what it shows"


def test_every_runnable_block_prints_exactly_the_output_shown_under_it(capsys):
    # WHY exact (docs/peps/0008): the quick start's printed lines are the promise ("ServoDriver: 16 pass, 0 fail"); a
    # block importing a driver package (driver_moteus) is the shape, not run, and has no output block under it.
    shown_blocks = _quickstart() + _section(CHECK_A_DRIVER, "failing-driver")
    pairs = re.findall(r"```python\n(.*?)```\s*```text\n(.*?)```", shown_blocks, re.S)
    assert len(pairs) == 2, "the quick start and its continuation show two runnable blocks, each with its output"
    for code, shown in pairs:
        exec(compile(code, "README block", "exec"), {})
        assert capsys.readouterr().out == shown
