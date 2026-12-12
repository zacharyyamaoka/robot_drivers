"""The README's quick start is run, not trusted: it is the first thing anyone copies."""

import re
from pathlib import Path

README = Path(__file__).resolve().parents[1] / "README.md"


def _quickstart() -> str:
    return README.read_text(encoding="utf-8").split("[start:quickstart]")[1].split("[end:quickstart]")[0]


def test_quickstart_runs(capsys):
    code = re.search(r"```python\n(.*?)```", _quickstart(), re.S).group(1)
    exec(compile(code, "README quick start", "exec"), {})
    assert capsys.readouterr().out.strip(), "the quick start should print what it shows"


def test_every_runnable_block_prints_exactly_the_output_shown_under_it(capsys):
    # WHY exact (docs/peps/0008): the quick start's printed lines are the promise ("ServoDriver: 15 pass, 0 fail"); a
    # block importing a driver package (driver_moteus) is the shape, not run, and has no output block under it.
    pairs = re.findall(r"```python\n(.*?)```\s*```text\n(.*?)```", _quickstart(), re.S)
    assert len(pairs) == 2, "the quick start shows two runnable blocks, each with its output"
    for code, shown in pairs:
        exec(compile(code, "README block", "exec"), {})
        assert capsys.readouterr().out == shown
