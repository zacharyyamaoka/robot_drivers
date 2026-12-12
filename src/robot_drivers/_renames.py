"""Old public names that still import, each with a DeprecationWarning naming its new one (docs/peps/0008).

    __getattr__ = renamed(__name__, {"Servo": "ServoDriver"}, globals())

WHY a module `__getattr__` and not a plain alias: a plain alias imports silently, so nobody learns the new name; this
keeps every downstream import working (no repo breaks) and says what to change.
"""

from __future__ import annotations

import warnings
from collections.abc import Callable, Mapping
from typing import Any


def renamed(module: str, names: Mapping[str, str | tuple[str, str]], namespace: Mapping[str, Any]) -> Callable[[str], Any]:
    """A module `__getattr__` resolving each old name in `names` to the object `namespace[new name]`, warning. A value
    is the new name (the note is docs/peps/0008) or `(new name, note)`."""

    def __getattr__(name: str) -> Any:
        entry = names.get(name)
        if entry is None:
            raise AttributeError(f"module {module!r} has no attribute {name!r}")
        new, note = (entry, "docs/peps/0008") if isinstance(entry, str) else entry
        warnings.warn(f"{module}.{name} is {new} now ({note})", DeprecationWarning, stacklevel=2)
        return namespace[new]

    return __getattr__


__all__ = ["renamed"]
