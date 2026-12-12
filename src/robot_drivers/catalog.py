"""The driver descriptions: every driver type's page and standard utilities as one JSON file, generated, committed, and
shipped in the wheel (``robot_drivers/driver_descriptions.json``; ``contracts.json``, its name before the description
rename, is a symlink to it and ships as a copy).

    robot-drivers descriptions --write   # regenerate src/robot_drivers/driver_descriptions.json from CONTRACTS
    robot-drivers descriptions --check   # THE GATE: exit 1 when the committed file is stale (`contracts` still works)

WHY renamed (Zach, 2026-12-11: the Contract is "just serializing the protocol as raw data"): each entry describes a
protocol, it is not a second contract. WHY the old name and schema stay: RobotDx (io-monitor io_facts/contract_catalog.py)
reads ``contracts.json`` from a driver's env and gates on the ``robot-drivers-contracts/1`` schema; a driver pinning this
version must keep showing pages. Drop the symlink once RobotDx reads the new name.

    from robot_drivers import catalog
    catalog.build()["contracts"]["servo"]["utilities"]   # [{"name": "check_comms", "title": ..., ...}, ...]

WHY a data file and not an import (2026-12-11, the RobotDx device-pages contract; docs/peps/0007): RobotDx shows a
device's page and its standard utilities before any owner runs, and it never imports a driver or robot_drivers. It reads
this file with ``json`` from the driver's own env (``<driver>/.venv/lib/python3.*/site-packages/robot_drivers/``), which
is exactly the robot_drivers version that driver pins, with no subprocess.

The file (``robot-drivers-contracts/1``)::

    {"schema": "robot-drivers-contracts/1", "robot_drivers": {"version": "0.1.0"},
     "contracts": {"servo": {"key": "servo", "part_type": "servo", "kind": "",
                             "page": <robot_drivers.page.page_json(contract.page, contract)> | null,
                             "utilities": [{"name", "title", "summary", "side_effect"}, ...]}, ...}}

A contract's utilities come from its module's ``UTILITIES`` (a tuple of robot_models ``Utility``, or a mapping of them by
contract key), in the order ``Contract.utilities`` names them. A name that does not resolve is an error, never a gap.
"""

from __future__ import annotations

import difflib
import json
import sys
import tomllib
from collections.abc import Mapping
from pathlib import Path
from typing import Any

SCHEMA = "robot-drivers-contracts/1"
PATH = Path(__file__).with_name("driver_descriptions.json")
LEGACY_NAME = "contracts.json"
LEGACY_PATH = PATH.with_name(LEGACY_NAME)
"""The catalog's name before the description rename: a relative symlink to PATH (a real copy in the wheel)."""
UTILITY_KEYS = ("name", "title", "summary", "side_effect")


def version() -> str:
    """robot_drivers' version: the source tree's pyproject when there is one (a checkout), else the installed metadata."""
    pyproject = Path(__file__).resolve().parents[2] / "pyproject.toml"
    try:
        project = tomllib.loads(pyproject.read_text(encoding="utf-8"))["project"]
        if project.get("name") == "robot-drivers":
            return str(project["version"])
    except (OSError, KeyError, tomllib.TOMLDecodeError):
        pass
    from importlib.metadata import version as installed  # noqa: PLC0415

    return installed("robot-drivers")


def contract_utilities(contract: Any) -> list:
    """The full robot_models ``Utility`` objects ``contract.utilities`` names, from its module's ``UTILITIES``."""
    module = sys.modules[contract.protocol.__module__]
    offered = getattr(module, "UTILITIES", ())
    if isinstance(offered, Mapping):
        offered = offered.get(contract.key, ())
    by_name = {utility.name: utility for utility in offered}
    missing = [name for name in contract.utilities if name not in by_name]
    if missing:
        raise ValueError(f"contract {contract.key!r} names utilities {missing} that {module.__name__}.UTILITIES does not "
                         f"define (it has {sorted(by_name)})")
    return [by_name[name] for name in contract.utilities]


def contract_entry(contract: Any) -> dict:
    """One contract's catalog entry: key, part type, kind, its page as JSON (or None), its standard utilities and the
    optional ones a driver of the type may offer (`optional_utilities`: the common startup / open_console, then the
    type's own; docs/research/driver-utilities-2026-12-11.md). A reader that knows only `utilities` is unaffected."""
    from robot_drivers.driver_type import optional_utilities_of  # noqa: PLC0415
    from robot_drivers.page import Page, page_json  # noqa: PLC0415

    page = page_json(contract.page, contract) if isinstance(contract.page, Page) else None
    return {"key": contract.key, "part_type": contract.part_type, "kind": contract.kind, "page": page,
            "utilities": [{key: getattr(utility, key) for key in UTILITY_KEYS}
                          for utility in contract_utilities(contract)],
            "optional_utilities": [{key: getattr(utility, key) for key in UTILITY_KEYS}
                                   for utility in optional_utilities_of(contract.protocol)]}


def build() -> dict:
    """The catalog of every contract in ``robot_drivers.CONTRACTS``, keys sorted."""
    from robot_drivers import CONTRACTS  # noqa: PLC0415

    return {"schema": SCHEMA, "robot_drivers": {"version": version()},
            "contracts": {key: contract_entry(CONTRACTS[key]) for key in sorted(CONTRACTS)}}


def text(data: dict | None = None) -> str:
    return json.dumps(build() if data is None else data, indent=1, ensure_ascii=False) + "\n"


def _legacy(path: Path) -> Path:
    return path.with_name(LEGACY_NAME)


def write(path: Path = PATH) -> bool:
    """Write the catalog to ``path`` and point ``contracts.json`` beside it at it; True when anything changed."""
    path = Path(path)
    new = text()
    old = path.read_text(encoding="utf-8") if path.is_file() else None
    changed = new != old
    if changed:
        path.write_text(new, encoding="utf-8")
    legacy = _legacy(path)
    if legacy != path and not (legacy.is_symlink() and legacy.readlink() == Path(path.name)):
        if legacy.is_symlink() or legacy.exists():
            legacy.unlink()
        legacy.symlink_to(path.name)
        changed = True
    return changed


_WRITE = "run `robot-drivers descriptions --write` (was `robot-drivers contracts --write`)"


def _stale(path: Path, new: str) -> list[str]:
    if not path.is_file():
        return [f"{path} is missing: {_WRITE}"]
    old = path.read_text(encoding="utf-8")
    if old == new:
        return []
    diff = list(difflib.unified_diff(old.splitlines(), new.splitlines(), "committed", "generated", lineterm="", n=1))
    shown = "\n".join(diff[:40]) + ("\n..." if len(diff) > 40 else "")
    return [f"{path} is stale (it does not equal the driver types in code): {_WRITE}\n{shown}"]


def check(path: Path = PATH) -> list[str]:
    """What is wrong with the committed catalog at ``path`` and its old name beside it ([] = both equal ``build()``)."""
    path = Path(path)
    new = text()
    problems = _stale(path, new)
    legacy = _legacy(path)
    if legacy != path and not problems:
        problems = _stale(legacy, new)
    return problems


__all__ = ["LEGACY_NAME", "LEGACY_PATH", "PATH", "SCHEMA", "UTILITY_KEYS", "build", "check", "contract_entry", "contract_utilities", "text", "version",
           "write"]
