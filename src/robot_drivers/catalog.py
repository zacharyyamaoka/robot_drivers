"""The contract catalog: every contract's page and standard utilities as one JSON file, generated, committed, and shipped
in the wheel (``robot_drivers/contracts.json``).

    robot-drivers contracts --write      # regenerate src/robot_drivers/contracts.json from CONTRACTS
    robot-drivers contracts --check      # THE GATE: exit 1 when the committed file is stale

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
PATH = Path(__file__).with_name("contracts.json")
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
    """One contract's catalog entry: key, part type, kind, its page as JSON (or None) and its standard utilities."""
    from robot_drivers.page import Page, page_json  # noqa: PLC0415

    page = page_json(contract.page, contract) if isinstance(contract.page, Page) else None
    return {"key": contract.key, "part_type": contract.part_type, "kind": contract.kind, "page": page,
            "utilities": [{key: getattr(utility, key) for key in UTILITY_KEYS}
                          for utility in contract_utilities(contract)]}


def build() -> dict:
    """The catalog of every contract in ``robot_drivers.CONTRACTS``, keys sorted."""
    from robot_drivers import CONTRACTS  # noqa: PLC0415

    return {"schema": SCHEMA, "robot_drivers": {"version": version()},
            "contracts": {key: contract_entry(CONTRACTS[key]) for key in sorted(CONTRACTS)}}


def text(data: dict | None = None) -> str:
    return json.dumps(build() if data is None else data, indent=1, ensure_ascii=False) + "\n"


def write(path: Path = PATH) -> bool:
    """Write the catalog to ``path``; True when the file changed."""
    path = Path(path)
    new = text()
    old = path.read_text(encoding="utf-8") if path.is_file() else None
    if new == old:
        return False
    path.write_text(new, encoding="utf-8")
    return True


def check(path: Path = PATH) -> list[str]:
    """What is wrong with the committed catalog at ``path`` ([] = it equals ``build()``)."""
    path = Path(path)
    if not path.is_file():
        return [f"{path} is missing: run `robot-drivers contracts --write`"]
    old = path.read_text(encoding="utf-8")
    new = text()
    if old == new:
        return []
    diff = list(difflib.unified_diff(old.splitlines(), new.splitlines(), "committed", "generated", lineterm="", n=1))
    shown = "\n".join(diff[:40]) + ("\n..." if len(diff) > 40 else "")
    return [f"{path} is stale (it does not equal the contracts in code): run `robot-drivers contracts --write`\n{shown}"]


__all__ = ["PATH", "SCHEMA", "UTILITY_KEYS", "build", "check", "contract_entry", "contract_utilities", "text", "version",
           "write"]
