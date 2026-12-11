"""The driver registry: every implemented driver's D-ladder, from real test runs, never from README prose.

    robot-drivers status                 # the last ledger as a table (docs/registry/ledger.json)
    robot-drivers status --run           # run every declared driver's rulers now, write the ledger, then print it
    robot-drivers status --json          # the ledger itself, for agents

Each driver declares itself in ITS OWN repo, in `robot-driver.toml` (schema `robot-driver/1`):

    schema = "robot-driver/1"
    [[driver]]
    name = "driver_moteus"                 # the row's name
    part_types = ["servo"]                 # Contract keys it answers (robot_drivers.CONTRACTS)
    rulers = "tests/test_driver_rulers.py" # the pytest file (or node id) that runs its ladder
    backend = "twin"                       # what the rulers run on: "twin" (the firmware twin) or "real"
    # optional: rungs = { "test_conformance" = "D2" } maps its own test names to rungs when it has no DriverRulers

robot_drivers only aggregates and lint-checks (`lint`): it never keeps a fact about a driver. A cell per rung is
`pass` (at least one test passed, none failed), `fail` (any failed or errored), `skip` with the reasons (every test
skipped: a rung that needs the device, a codec not declared yet, ...), or `not declared` (no test of that rung ran). A
rung that needs the real rig and could not run reads `skip: hardware off`, never pass or fail.

WHY (Zach, 2026-12-10, the registry ask; vault memory feedback_decentralized_self_description): "each driver declares
itself in its own repo ... robot_drivers only aggregates and lint-checks"; statuses come from runs, so the page cannot
claim more than a test showed.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import re
import subprocess
import sys
import tempfile
import tomllib
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass, field
from pathlib import Path

RUNGS = ("D0", "D1", "D2", "D2-inner", "D3", "D4")
RUNG_TITLES = {"D0": "vendor only", "D1": "our driver (msgs round trip)", "D2": "firmware twin (replay)",
               "D2-inner": "twin on the standard model", "D3": "like_keras component", "D4": "RobotDx"}
HARDWARE_RUNGS = ("D0", "D4")
"""Rungs whose ruler needs the real rig (the device itself, or RobotDx's host on it)."""
ROOT = Path(__file__).resolve().parents[2]
LEDGER = ROOT / "docs" / "registry" / "ledger.json"
DECLARATION = "robot-driver.toml"
NO_DEVICE = ["/usr/bin/python3", "-I", "/home/bam/arm_motion_bench/scripts/no_device_run.py", "--"]

# WHY by test name: DriverRulers' test names ARE the rung (robot_drivers.ladder.LEVELS names them); a driver with its
# own tests maps them in its declaration (`rungs`).
_BY_NAME = (
    (re.compile(r"^test_d0_"), "D0"),
    (re.compile(r"^test_d1_"), "D1"),
    (re.compile(r"^test_(twin_conformance|recorded_sessions_replay_identically|a_doctored_recording_fails_the_replay|"
                r"a_twin_that_ignores_commands_fails_conformance)"), "D2"),
    (re.compile(r"^test_(inner_model_conformance|an_inner_model_that_ignores_commands|the_twin_runs_on_the_standard_model)"),
     "D2-inner"),
    (re.compile(r"^test_d3_"), "D3"),
    (re.compile(r"^test_d4_"), "D4"),
)


@dataclass(frozen=True)
class Declaration:
    """One `[[driver]]` of a repo's robot-driver.toml."""

    repo: Path
    name: str
    part_types: tuple[str, ...]
    rulers: str
    backend: str = "twin"
    rungs: dict[str, str] = field(default_factory=dict)


@dataclass
class Cell:
    status: str  # pass | fail | skip | not declared
    reasons: list[str] = field(default_factory=list)
    passed: int = 0
    failed: int = 0
    skipped: int = 0


def discover(roots: list[Path]) -> list[Declaration]:
    """Every `[[driver]]` in `<root>/*/robot-driver.toml` (one level down, as package_graph reads package.toml)."""
    found = []
    for root in roots:
        for path in sorted(Path(root).glob(f"*/{DECLARATION}")):
            data = tomllib.loads(path.read_text(encoding="utf-8"))
            for entry in data.get("driver", []):
                found.append(Declaration(repo=path.parent, name=entry["name"], part_types=tuple(entry["part_types"]),
                                         rulers=entry["rulers"], backend=entry.get("backend", "twin"),
                                         rungs=dict(entry.get("rungs", {}))))
    return found


def lint(declaration: Declaration) -> list[str]:
    """What a declaration claims that its repo does not back up ([] = clean)."""
    from robot_drivers import CONTRACTS  # noqa: PLC0415

    problems = []
    unknown = [key for key in declaration.part_types if key not in CONTRACTS]
    if unknown:
        problems.append(f"part_types {unknown} are not robot_drivers contracts ({sorted(CONTRACTS)})")
    rulers = declaration.repo / declaration.rulers.split("::")[0]
    if not rulers.is_file():
        problems.append(f"rulers {declaration.rulers} does not exist in {declaration.repo}")
    elif not declaration.rungs and "DriverRulers" not in rulers.read_text(encoding="utf-8"):
        problems.append(f"{declaration.rulers} adopts no DriverRulers and the declaration maps no rungs")
    if declaration.backend not in ("twin", "real"):
        problems.append(f"backend {declaration.backend!r} is neither 'twin' nor 'real'")
    bad = {test: rung for test, rung in declaration.rungs.items() if rung not in RUNGS}
    if bad:
        problems.append(f"rungs {bad} name no rung of {RUNGS}")
    return problems


def rung_of(test_name: str, declaration: Declaration) -> str | None:
    bare = test_name.split("[")[0]
    if bare in declaration.rungs:
        return declaration.rungs[bare]
    for pattern, rung in _BY_NAME:
        if pattern.match(bare):
            return rung
    return None


def _command(declaration: Declaration, junit: Path) -> list[str]:
    # WHY the driver's own environment plus robot_drivers on top: the rulers judge the driver as its users run it, and
    # the overlay is how a driver repo without robot_drivers in its lock still reaches the rulers (docs/peps/0001).
    return [*NO_DEVICE, "uv", "run", "--project", str(declaration.repo), "--frozen", "--with-editable", str(ROOT),
            "python", "-m", "pytest", "-q", "-p", "no:cacheprovider", "-rs", f"--junitxml={junit}",
            declaration.rulers]


def cells_of(cases: list[tuple[str, str, str]], declaration: Declaration, *, hardware_off: str | None = None
             ) -> dict[str, Cell]:
    """One cell per rung from (test name, outcome, message) triples: the pure half of `run`."""
    cells = {rung: Cell("not declared") for rung in RUNGS}
    for name, outcome, message in cases:
        rung = rung_of(name, declaration)
        if rung is None:
            continue
        cell = cells[rung]
        if outcome == "passed":
            cell.passed += 1
        elif outcome == "skipped":
            cell.skipped += 1
            if not message.startswith("n/a") and message not in cell.reasons:
                cell.reasons.append(message)
        else:
            cell.failed += 1
            cell.reasons.append(f"{name}: {message}")
    for rung, cell in cells.items():
        if cell.failed:
            cell.status = "fail"
        elif cell.passed:
            cell.status = "pass"
        elif cell.skipped:
            cell.status = "skip"
            if hardware_off and rung in HARDWARE_RUNGS:
                cell.reasons = [f"hardware off ({hardware_off})"]
    return cells


def run(declaration: Declaration, *, hardware_off: str | None = None) -> dict:
    """Run one declaration's rulers; its ledger row."""
    with tempfile.TemporaryDirectory() as scratch:
        junit = Path(scratch) / "junit.xml"
        command = _command(declaration, junit)
        result = subprocess.run(command, cwd=declaration.repo, capture_output=True, text=True, check=False,
                                env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}, timeout=1800)
        cases = _cases(junit) if junit.is_file() else []
    cells = cells_of(cases, declaration, hardware_off=hardware_off)
    if not cases:
        for cell in cells.values():
            cell.status, cell.reasons = "fail", [f"no test ran (exit {result.returncode}): "
                                                 f"{(result.stdout + result.stderr).strip()[-400:]}"]
    return {"name": declaration.name, "repo": str(declaration.repo), "commit": _commit(declaration.repo),
            "part_types": list(declaration.part_types), "backend": declaration.backend, "rulers": declaration.rulers,
            "ran_at": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
            "command": " ".join(command[len(NO_DEVICE):]), "exit_code": result.returncode,
            "lint": lint(declaration), "cells": {rung: asdict(cell) for rung, cell in cells.items()}}


def _cases(junit: Path) -> list[tuple[str, str, str]]:
    out = []
    for case in ET.parse(junit).getroot().iter("testcase"):
        outcome, message = "passed", ""
        for child in case:
            if child.tag in ("failure", "error"):
                outcome, message = "failed", (child.get("message") or "").splitlines()[0][:300] if child.get("message") else child.tag
            elif child.tag == "skipped":
                outcome, message = "skipped", (child.get("message") or "").strip()
        out.append((case.get("name", ""), outcome, message))
    return out


def _commit(repo: Path) -> str:
    result = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                            check=False)
    dirty = subprocess.run(["git", "-C", str(repo), "status", "--porcelain", "--untracked-files=no"],
                           capture_output=True, text=True, check=False).stdout.strip()
    return result.stdout.strip() + ("+dirty" if dirty else "")


def collect(roots: list[Path], *, hardware_off: str | None = None, ledger: Path = LEDGER) -> dict:
    rows = [run(declaration, hardware_off=hardware_off) for declaration in discover(roots)]
    data = {"schema": "robot-drivers-ledger/1", "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
            "hardware": f"off ({hardware_off})" if hardware_off else "on", "rungs": list(RUNGS),
            "rung_titles": RUNG_TITLES, "drivers": rows}
    ledger.parent.mkdir(parents=True, exist_ok=True)
    ledger.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    return data


def cell_text(cell: dict) -> str:
    if cell["status"] in ("skip", "fail") and cell["reasons"]:
        return f"{cell['status']}: {cell['reasons'][0]}"
    return cell["status"]


def table(data: dict) -> str:
    """The ledger as a plain-text table, one row per driver."""
    lines = [f"driver ladder · ran {data['generated_at']} · hardware {data['hardware']}"]
    for row in data["drivers"]:
        lines.append(f"\n{row['name']}  ({', '.join(row['part_types'])}; {row['backend']}; {row['commit']}; {row['ran_at']})")
        for rung in data["rungs"]:
            lines.append(f"  {rung:<9} {cell_text(row['cells'][rung])}")
        for problem in row["lint"]:
            lines.append(f"  LINT      {problem}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="robot-drivers")
    sub = parser.add_subparsers(dest="command", required=True)
    status = sub.add_parser("status", help="every declared driver's D-ladder (from the ledger, or --run)")
    status.add_argument("--run", action="store_true", help="run every driver's rulers now and rewrite the ledger")
    status.add_argument("--roots", nargs="*", type=Path, default=[Path.home()],
                        help="folders whose */robot-driver.toml are read (default: ~)")
    status.add_argument("--hardware-off", metavar="UNTIL", default=None,
                        help="the rig is off: a skipped hardware rung reads 'hardware off (UNTIL)'")
    status.add_argument("--json", action="store_true", help="print the ledger as JSON")
    status.add_argument("--ledger", type=Path, default=LEDGER)
    args = parser.parse_args(argv)
    if args.run:
        data = collect(args.roots, hardware_off=args.hardware_off, ledger=args.ledger)
    elif args.ledger.is_file():
        data = json.loads(args.ledger.read_text(encoding="utf-8"))
    else:
        print(f"no ledger at {args.ledger}: run `robot-drivers status --run`", file=sys.stderr)
        return 1
    print(json.dumps(data, indent=2) if args.json else table(data))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
