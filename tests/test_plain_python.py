"""robot_drivers is plain Python: no module imports like_keras or robot_components when it is imported.

Zach, 2026-12-11: "robot component almost has like the registry of robot components that you can add to the system
... everything else is just really kind of like pure functional standard library. And then we only add the
asynchronous stuff ... right at the end". The driver -> component wrapping lives in robot_components
(`robot_components.component`); `robot_drivers.component` is a deprecated shim over it.

Allowed: imports inside a function body (launcher.py builds a Deployment lazily; driver_rulers' D3 ruler), and the
shim `component.py` (a re-export). Held red: a planted violation must fail the same checker.
"""

from __future__ import annotations

import ast
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src" / "robot_drivers"
FORBIDDEN = {"like_keras", "robot_components"}
SHIM = {"component.py"}  # WHY: the deprecated re-export of robot_components.component (docs/peps/0001 amendment)


def _module_level_imports(tree: ast.AST) -> set[str]:
    """Roots imported when the module runs: everything outside a function body (if/try/class bodies run on import)."""
    found: set[str] = set()

    def visit(node: ast.AST) -> None:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            return
        if isinstance(node, ast.Import):
            found.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            found.add(node.module.split(".")[0])
        for child in ast.iter_child_nodes(node):
            visit(child)

    visit(tree)
    return found


def violations(src: Path = SRC) -> list[str]:
    bad = []
    for path in sorted(src.rglob("*.py")):
        if path.name in SHIM:
            continue
        roots = _module_level_imports(ast.parse(path.read_text(encoding="utf-8")))
        bad += [f"{path.name}: imports {root} at module level" for root in sorted(roots & FORBIDDEN)]
    return bad


def test_no_module_imports_like_keras_or_robot_components_at_module_level():
    assert violations() == []


def test_the_checker_goes_red_on_planted_violations_and_allows_lazy_imports(tmp_path):
    (tmp_path / "servo.py").write_text("import like_keras\n")
    (tmp_path / "camera.py").write_text("try:\n    from robot_components import component\nexcept ImportError:\n    pass\n")
    (tmp_path / "launcher.py").write_text("def build():\n    import like_keras as lk\n    return lk\n")
    (tmp_path / "component.py").write_text("from robot_components import component\n")
    assert violations(tmp_path) == ["camera.py: imports robot_components at module level",
                                    "servo.py: imports like_keras at module level"]


def test_the_launcher_builds_from_robot_components():
    """The default owner wraps a part with robot_components.component, not the shim."""
    source = (SRC / "launcher.py").read_text(encoding="utf-8")
    assert "from robot_drivers.component import component" not in source
    assert "from robot_components import component" in source
