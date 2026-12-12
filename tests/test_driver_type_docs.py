"""The Reference › Driver types pages are generated from the code and must match it (tools/make_driver_type_docs.py).

    uv run --project . --group dev pytest tests/test_driver_type_docs.py -q
    python tools/make_driver_type_docs.py      # regenerate after changing a protocol, a utility or a generic driver
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools" / "make_driver_type_docs.py"


def _tool():
    spec = importlib.util.spec_from_file_location("_make_driver_type_docs", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_every_driver_type_page_is_current():
    tool = _tool()
    stale = [str(path.relative_to(ROOT)) for path, text in tool.pages().items()
             if not path.is_file() or path.read_text(encoding="utf-8") != text]
    assert not stale, f"stale driver type pages {stale}: run `python tools/make_driver_type_docs.py`"


def test_every_driver_type_page_is_in_the_nav():
    nav = (ROOT / "mkdocs.yml").read_text(encoding="utf-8")
    missing = [entry for entry in _tool().nav_entries() if entry not in nav]
    assert not missing, f"mkdocs.yml nav lacks {missing}"


def test_every_generated_page_shows_its_protocol_source_first():
    for path, text in _tool().pages().items():
        if path.name == "index.md":
            continue
        protocol_at = text.index("## The protocol")
        assert text.index('--8<-- "src/robot_drivers/') > protocol_at, path.name
        assert text.index("--8<--") < text.index("## Calls at a glance"), f"{path.name}: the source leads the page"
