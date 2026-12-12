"""MkDocs hook: fail the strict build when a Reference › Driver types page is stale.

The pages are committed (tools/make_driver_type_docs.py writes them, tests/test_driver_type_docs.py holds them to the
code). This hook re-derives them before the build and logs a WARNING naming each stale one, so `mkdocs build --strict`
stops instead of publishing a page that disagrees with the protocol it documents. It never writes: a build that edits
committed files is a surprise.
"""

from __future__ import annotations

import importlib.util
import logging
from pathlib import Path

log = logging.getLogger("mkdocs.hooks.driver_types")
TOOL = Path(__file__).resolve().parents[1] / "make_driver_type_docs.py"


def on_pre_build(config, **kwargs):
    spec = importlib.util.spec_from_file_location("_make_driver_type_docs", TOOL)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    for path, text in tool.pages().items():
        if not path.is_file() or path.read_text(encoding="utf-8") != text:
            log.warning("driver type page %s is stale: run `python tools/make_driver_type_docs.py`",
                        path.relative_to(tool.ROOT))
