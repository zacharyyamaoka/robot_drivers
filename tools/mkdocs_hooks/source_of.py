"""MkDocs hook: `<!-- source-of: robot_drivers.ladder.LEVELS -->` becomes a snippet block of that object's real lines.

The marker is replaced, at its own indentation (so it works inside a `=== "Source"` tab), by a fenced python block
holding `--8<-- "src/...py:FIRST:LAST"`, the line range computed from the code at build time (`inspect` for a function
or class, `ast` for a module-level assignment). pymdownx.snippets then pulls the lines in.

WHY computed, not typed (AGENTS.md "Docs: rendered view first, the real source one click away": "Pages written by a
generator compute these line ranges from the code"): a hand-typed `:110:123` range drifts the first time someone adds a
line above it, and the page then shows the wrong code without any build error. An unknown name is a build WARNING, so
`mkdocs build --strict` fails instead.
"""

from __future__ import annotations

import ast
import importlib
import inspect
import logging
import re
import sys
from pathlib import Path

log = logging.getLogger("mkdocs.hooks.source_of")
ROOT = Path(__file__).resolve().parents[2]
MARKER = re.compile(r"^(?P<indent>[ \t]*)<!-- source-of: (?P<name>[\w.]+) -->[ \t]*$", re.M)


def _module_and_attr(dotted: str):
    parts = dotted.split(".")
    for cut in range(len(parts) - 1, 0, -1):
        try:
            module = importlib.import_module(".".join(parts[:cut]))
        except ImportError:
            continue
        return module, parts[cut:]
    raise ImportError(dotted)


def lines_of(dotted: str) -> tuple[str, int, int]:
    """(repo-relative path, first line, last line) of `dotted`."""
    if str(ROOT / "src") not in sys.path:
        sys.path.insert(0, str(ROOT / "src"))
    module, attrs = _module_and_attr(dotted)
    path = Path(inspect.getsourcefile(module)).resolve()
    obj = module
    for attr in attrs:
        obj = getattr(obj, attr)
    if inspect.isclass(obj) or inspect.isfunction(obj):
        source, first = inspect.getsourcelines(obj)
        return path.relative_to(ROOT).as_posix(), first, first + len(source) - 1
    # a module-level assignment (a constant, a table): find it in the module's syntax tree
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in tree.body:
        targets = node.targets if isinstance(node, ast.Assign) else [node.target] if isinstance(node, ast.AnnAssign) else []
        if any(isinstance(t, ast.Name) and t.id == attrs[-1] for t in targets):
            return path.relative_to(ROOT).as_posix(), node.lineno, node.end_lineno
    raise LookupError(f"{dotted}: no class, function or module-level assignment of that name")


def on_page_markdown(markdown, page, config, files, **kwargs):
    def block(match: re.Match) -> str:
        indent, name = match["indent"], match["name"]
        try:
            path, first, last = lines_of(name)
        except Exception as error:  # noqa: BLE001  WHY: any failure is a broken page; say which, fail --strict
            log.warning("%s: <!-- source-of: %s --> cannot be resolved: %s", page.file.src_uri, name, error)
            return match.group(0)
        return "\n".join(f"{indent}{line}" for line in (
            f'```python title="{path}" linenums="{first}"', f'--8<-- "{path}:{first}:{last}"', "```"))

    return MARKER.sub(block, markdown)
