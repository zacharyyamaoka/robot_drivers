"""The driver registry: every implemented driver's D-ladder, from real test runs, never from README prose.

    robot-drivers status                 # the last ledger as a table (docs/registry/ledger.json)
    robot-drivers status --run           # run every declared driver's rulers now, write the ledger, then print it
    robot-drivers status --json          # the ledger itself, for agents
    robot-drivers check [<repo> ...]     # THE GATE: red (exit 1) on any wrong declaration; no repo = every driver
    robot-drivers add <repo> --from-device 1-3   # read a plugged device (sysfs only), write its [[driver.match]]
    robot-drivers match [<device> ...]   # which driver claims each plugged device, and how strongly
    robot-drivers descriptions --check   # robot_drivers/driver_descriptions.json equals the code; --write (was `contracts`)
    robot-drivers install-rules          # udev node permissions only (prints the sudo line); start / stop / status a
                                         # device: `lk start|stop|status <device>` (like_keras, docs/peps/0006)

Each driver declares itself in ITS OWN repo, in `robot-driver.toml` (schema `robot-driver/2`; `robot-driver/1` still
loads and claims no device):

    schema = "robot-driver/2"
    [[driver]]
    name = "driver_moteus"                 # the row's name
    part_types = ["servo"]                 # Contract keys it answers (robot_drivers.CONTRACTS)
    rulers = "tests/test_driver_rulers.py" # the pytest file (or node id) that runs its ladder
    backend = "twin"                       # what the rulers run on: "twin" (the firmware twin) or "real"
    # optional: rungs = { "test_conformance" = "D2" } maps its own test names to rungs when it has no DriverRulers

    [[driver.match]]                       # one per device pattern it claims (robot_drivers.devices)
    key = "usb:0483:5740"                  # a robot_msgs address_key pattern: usb: / can: / eth: / net: / host: ...
    product = "fdcanusb"                   # USB: the manufacturer / product string it must carry (one is required)
    contract = "can_bus"                   # the CONTRACTS key of the row it claims (default: the one part type)
    children = ["servo", "conveyor"]       # CONTRACTS keys an owner finds behind it (a scan); RobotDx notes them
    owner = "driver_moteus_owner.launch:deployment"  # what the launcher runs (docs/peps/0006): EXACTLY ONE of
    # part = "driver_x:Camera.from_device"  #   owner = (device) -> lk.Deployment, for a device with children, or
    # part_type = "camera/rgbd"             #   part = (device) -> the driver, wrapped by the default one-component owner;
                                           #   part_type: its CONTRACTS key (default: the driver's only part type)

    [[driver.utility]]                     # optional, a driver's OWN utilities (never check_comms / reset / identify:
    name = "update_firmware"               # those come from the contract): robot_models' Utility fields, plus
    title = "Update firmware"
    summary = "flash the latest stable firmware (config backed up and restored)"
    side_effect = "changes"
    needs_owner = false                    # false = RobotDx may run it before attaching to the device's owner
    exclusive = true                       # the device must have NO owner (a flash); needs needs_owner = false
    contract = "servo"                     # the node it targets (default: the match's contract)
    module = "driver_moteus.ownerless"     # needs_owner = false: `python -I -m <module> --device <name> --utility <u>`

The match list is static data, like a udev rule or Home Assistant's manifest.json: matching a plugged device never
imports a driver (RobotDx reads these files with tomllib). `check` keeps it honest (docs/peps/0005).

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
import difflib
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

from robot_drivers import devices
from robot_drivers.devices import Match, Utility

# WHY no D4 and D3 = protocol (Zach, 2026-12-11: "the driver run kind of ends once you wrap it with the driver
# protocol"): the component rungs (like_keras component, RobotDx) are robot_components' C0-C2 now (robot_components.ladder).
RUNGS = ("D-plug", "D0", "D1", "D2", "D2-inner", "D3")
RUNG_TITLES = {"D-plug": "claims its device when plugged", "D0": "vendor only", "D1": "our driver (msgs round trip)", "D2": "firmware twin (replay)",
               "D2-inner": "twin on the standard model", "D3": "protocol"}
HARDWARE_RUNGS = ("D0",)
"""Rungs whose ruler needs the real rig (the device itself)."""
ROOT = Path(__file__).resolve().parents[2]
LEDGER = ROOT / "docs" / "registry" / "ledger.json"
DECLARATION = "robot-driver.toml"
SCHEMAS = ("robot-driver/1", "robot-driver/2")
DRIVER_FIELDS = ("name", "part_types", "rulers", "backend", "rungs", "match", "utility")
VENDOR_ONLY_FIELDS = ("driver", "script", "extra", "args", "env", "shares_device", "timeout_s")
# WHY a top-level [[vendor_only]] and not a [driver.vendor_only] field (2026-12-11): an older robot_drivers' `check`
# refuses any unknown [[driver]] field, and the launcher's deploy runs that check, so a driver declaring D0 inside its
# [[driver]] went red on a runner one commit behind. Older readers ignore an unknown top-level table.
PROBE = Path(__file__).with_name("discovery_probe.py")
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
    matches: tuple[Match, ...] = ()
    schema: str = "robot-driver/1"
    utilities: tuple[devices.Utility, ...] = ()  # reserved, optional [[driver.utility]] (shape-checked only)
    vendor_only: dict | None = None  # optional top-level [[vendor_only]]: how D0 runs its examples/00_vendor_only.py (vendor_only.py)


@dataclass
class Cell:
    status: str  # pass | fail | skip | not declared
    reasons: list[str] = field(default_factory=list)
    passed: int = 0
    failed: int = 0
    skipped: int = 0


def declared_repos(roots: list[Path]) -> list[Path]:
    """Every main checkout one level under `roots` holding a robot-driver.toml (a worktree, whose `.git` is a FILE, is a
    copy of a driver, not another driver), sorted."""
    return [path.parent for root in roots for path in sorted(Path(root).glob(f"*/{DECLARATION}"))
            if not (path.parent / ".git").is_file()]


def _match(item: dict, part_types) -> Match:
    """One ``[[driver.match]]`` table as a Match; ``contract`` defaults to the driver's part type when it has exactly one."""
    types = list(part_types) if isinstance(part_types, (list, tuple)) else []
    contract = item.get("contract", types[0] if len(types) == 1 else None)
    children = item.get("children", [])
    text = {name: item.get(name) if isinstance(item.get(name), str) else None for name in ("part", "owner", "part_type")}
    return Match(str(item["key"]), manufacturer=item.get("manufacturer"), product=item.get("product"),
                 contract=contract if isinstance(contract, str) else None,
                 children=tuple(str(child) for child in children) if isinstance(children, list) else (), **text)


def load(repo: Path) -> list[Declaration]:
    """The `[[driver]]` entries of one repo's robot-driver.toml, read leniently (`check` is the strict reader)."""
    data = tomllib.loads((Path(repo) / DECLARATION).read_text(encoding="utf-8"))
    schema = str(data.get("schema", "robot-driver/1"))
    found = []
    for entry in data.get("driver", []):
        matches = tuple(_match(item, entry.get("part_types"))
                        for item in entry.get("match", []) if isinstance(item, dict) and "key" in item)
        found.append(Declaration(repo=Path(repo), name=entry["name"], part_types=tuple(entry["part_types"]),
                                 rulers=entry["rulers"], backend=entry.get("backend", "twin"),
                                 rungs=dict(entry.get("rungs", {})), matches=matches, schema=schema,
                                 utilities=_utilities(entry),
                                 vendor_only=vendor_only_of(data, entry["name"])))
    return found


def vendor_only_of(data: dict, name: str) -> dict | None:
    """The top-level ``[[vendor_only]]`` table for driver `name`: the one naming it in ``driver``, else the one naming
    no driver when the file declares exactly one ``[[driver]]``."""
    tables = [item for item in data.get("vendor_only", []) if isinstance(item, dict)]
    named = [item for item in tables if item.get("driver") == name]
    if named:
        return dict(named[0])
    unnamed = [item for item in tables if "driver" not in item]
    return dict(unnamed[0]) if unnamed and len(data.get("driver", [])) == 1 else None


def _utilities(entry: dict) -> tuple[Utility, ...]:
    raw = entry.get("utility", [])
    return tuple(Utility(item["name"], item["title"], item["summary"], item["side_effect"],
                         needs_owner=item.get("needs_owner", True), exclusive=item.get("exclusive", False),
                         contract=item.get("contract"), module=item.get("module"))
                 for item in (raw if isinstance(raw, list) else [raw]) if not devices.utility_problems(item))


def discover(roots: list[Path]) -> list[Declaration]:
    """Every `[[driver]]` in `<root>/*/robot-driver.toml` (one level down, as package_graph reads package.toml). A file
    that does not parse is left out here; `robot-drivers check` names it."""
    found = []
    for repo in declared_repos(roots):
        try:
            found += load(repo)
        except (tomllib.TOMLDecodeError, KeyError, TypeError):
            continue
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


def run(declaration: Declaration, *, hardware_off: str | None = None, roots: list[Path] | None = None,
        hardware: bool | None = None) -> dict:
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
    cells["D-plug"] = plug_cell(declaration, roots=roots)  # WHY not from pytest: the replay is the gate's own, hardware-free
    # WHY D0 is the gate's own too: the rulers run inside the no-device sandbox, so the pytest D0 can only skip there;
    # the gate runs the vendor script outside it, and only when asked (robot_drivers.vendor_only).
    if not hardware_off:
        from robot_drivers import vendor_only  # noqa: PLC0415  WHY lazy: vendor_only imports Cell and Declaration from here

        d0 = vendor_only.cell(declaration, enabled=hardware)
        if d0.status != "not declared" or cells["D0"].status == "not declared":
            cells["D0"] = d0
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


def _hardware_env() -> bool:
    from robot_drivers.vendor_only import enabled_by_env  # noqa: PLC0415

    return enabled_by_env()


def collect(roots: list[Path], *, hardware_off: str | None = None, ledger: Path = LEDGER, hardware: bool | None = None) -> dict:
    rows = [run(declaration, hardware_off=hardware_off, roots=roots, hardware=hardware) for declaration in discover(roots)]
    data = {"schema": "robot-drivers-ledger/1", "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
            "hardware": f"off ({hardware_off})" if hardware_off else "on" if hardware or (hardware is None and _hardware_env())
            else "not asked (D0 skipped: --hardware)", "rungs": list(RUNGS),
            "rung_titles": RUNG_TITLES, "drivers": rows}
    ledger.parent.mkdir(parents=True, exist_ok=True)
    ledger.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    return data


# ----- the gate: `robot-drivers check` (Home Assistant's hassfest, for drivers) ----------------------------------------
@dataclass
class PlugResult:
    """One recorded device of a driver repo, replayed: who claims it, how strongly, and whether a same-ids stranger is."""

    fixture: str
    key: str
    strength: str | None  # the repo's own claim: strong | weak | None
    claimed_by: list[str]
    stranger_claimed: bool


@dataclass
class CheckResult:
    repo: Path
    problems: list[str] = field(default_factory=list)
    declarations: list[Declaration] = field(default_factory=list)
    plugged: list[PlugResult] = field(default_factory=list)
    discovery: str = ""  # one line: "agrees" | "no discovery.MATCHES" | "disagrees"

    @property
    def ok(self) -> bool:
        return not self.problems


def strict_load(repo: Path) -> tuple[list[Declaration], list[str]]:
    """The declarations of `repo` and every schema problem of its robot-driver.toml ([] problems = valid)."""
    from robot_drivers import CONTRACTS  # noqa: PLC0415
    path = Path(repo) / DECLARATION
    if not path.is_file():
        return [], [f"no {DECLARATION} in {repo}: a driver registers by declaring itself there (docs/how-to/add-a-device.md)"]
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as error:
        return [], [f"{DECLARATION} is not valid TOML: {error}"]
    problems = []
    schema = data.get("schema")
    if schema not in SCHEMAS:
        problems.append(f"schema {schema!r} is not one of {SCHEMAS}")
    entries = data.get("driver")
    if not isinstance(entries, list) or not entries:
        return [], [*problems, f"{DECLARATION} declares no [[driver]]: an empty declaration registers nothing"]
    vendor = data.get("vendor_only", [])
    names = [entry.get("name") for entry in entries if isinstance(entry, dict)]
    for index, item in enumerate(vendor if isinstance(vendor, list) else [vendor]):
        where = f"[[vendor_only]] #{index + 1}"
        if not isinstance(item, dict):
            problems.append(f"{where} must be a table ([[vendor_only]])")
            continue
        if strange := sorted(set(item) - set(VENDOR_ONLY_FIELDS)):
            problems.append(f"{where}: unknown field(s) {strange} (known: {list(VENDOR_ONLY_FIELDS)})")
        if "driver" in item and item["driver"] not in names:
            problems.append(f"{where}: driver {item['driver']!r} is no [[driver]] of this file ({names})")
        elif "driver" not in item and len(names) != 1:
            problems.append(f"{where}: name its driver (driver = ...): this file declares {len(names)} drivers")
        script = item.get("script", "examples/00_vendor_only.py")
        if not (Path(repo) / script).is_file():
            problems.append(f"{where}: script {script} does not exist")
    declarations = []
    for index, entry in enumerate(entries):
        where = f"[[driver]] #{index + 1}" + (f" ({entry['name']})" if isinstance(entry.get("name"), str) else "")
        unknown = sorted(set(entry) - set(DRIVER_FIELDS))
        if unknown:
            problems.append(f"{where}: unknown field(s) {unknown} (known: {list(DRIVER_FIELDS)})")
        missing = [name for name in ("name", "part_types", "rulers") if name not in entry]
        if missing:
            problems.append(f"{where}: missing {missing}")
            continue
        raw = entry.get("match", [])
        if raw and schema != "robot-driver/2":
            problems.append(f"{where}: [[driver.match]] needs schema = \"robot-driver/2\" (this file says {schema!r})")
        matches = []
        for item in raw if isinstance(raw, list) else [raw]:
            if not isinstance(item, dict) or "key" not in item:
                problems.append(f"{where}: a [[driver.match]] has no key")
                continue
            extra = sorted(set(item) - set(devices.MATCH_FIELDS))
            if extra:
                problems.append(f"{where}: match {item['key']!r} has unknown field(s) {extra} "
                                f"(known: {list(devices.MATCH_FIELDS)})")
            match = _match(item, entry.get("part_types"))
            problems += [f"{where}: {problem}" for problem in devices.problems_of(match)]
            problems += [f"{where}: {problem}" for problem in devices.match_problems(item, CONTRACTS)]
            problems += [f"{where}: {problem}" for problem in devices.run_problems(item, CONTRACTS, entry.get("part_types"))]
            matches.append(match)
        # WHY: a utility targets a node this driver's rows show (a match's contract or one of its children); any other
        # key is a utility RobotDx would never offer.
        nodes = {key for m in matches for key in (m.contract, *m.children) if key}
        raw_utilities = entry.get("utility", [])
        for item in raw_utilities if isinstance(raw_utilities, list) else [raw_utilities]:
            found = devices.utility_problems(item)
            problems += [f"{where}: {problem}" for problem in found]
            target = item.get("contract") if isinstance(item, dict) else None
            if not found and target is not None and target not in nodes:
                known = "a robot_drivers contract" if target in CONTRACTS else f"not a robot_drivers contract ({sorted(CONTRACTS)})"
                problems.append(f"{where}: utility {item['name']!r}: contract {target!r} is {known}, but no match of "
                                f"this driver claims it or names it in children ({sorted(nodes)})")
        declaration = Declaration(repo=Path(repo), name=entry["name"], part_types=tuple(entry["part_types"]),
                                  rulers=entry["rulers"], backend=entry.get("backend", "twin"),
                                  rungs=dict(entry.get("rungs", {})), matches=tuple(matches), schema=str(schema),
                                  utilities=_utilities(entry),
                                  vendor_only=vendor_only_of(data, entry["name"]))
        problems += [f"{where}: {problem}" for problem in lint(declaration)]
        declarations.append(declaration)
    return declarations, problems


def _package(repo: Path) -> str | None:
    """The import name of a driver repo's package: `src/<name>/__init__.py` (the project's own name first)."""
    candidates = sorted(path.parent.name for path in (Path(repo) / "src").glob("*/__init__.py"))
    try:
        project = tomllib.loads((Path(repo) / "pyproject.toml").read_text(encoding="utf-8"))["project"]["name"]
        own = project.replace("-", "_")
        if own in candidates:
            return own
    except (OSError, KeyError, tomllib.TOMLDecodeError):
        pass
    return candidates[0] if candidates else None


def probe_discovery(python: list[str], package: str, *, extra_path: list[Path] = (), cwd: Path | None = None,
                    timeout_s: float = 300) -> dict | None:
    """`{"patterns": [...], "strings": {...}}` from `package`'s discovery.MATCHES / MATCH_STRINGS, read by `python` (a
    command prefix running the driver's own interpreter); None when the driver has no MATCHES."""
    command = [*python, "-I", str(PROBE), "--package", package,
               *(arg for path in extra_path for arg in ("--path", str(path)))]
    done = subprocess.run(command, cwd=cwd, stdin=subprocess.DEVNULL, capture_output=True, text=True, check=False,
                          env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}, timeout=timeout_s)
    if done.returncode != 0:
        raise RuntimeError((done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1])
    return json.loads(done.stdout.strip().splitlines()[-1])


def probe_modules(python: list[str], modules: list[str], *, extra_path: list[Path] = (), cwd: Path | None = None,
                  timeout_s: float = 300) -> dict[str, str]:
    """``{module: "<ExceptionType>: <message>"}`` for each of ``modules`` that does not import under ``python`` (a command
    prefix running the driver's own interpreter, isolated with -I); {} = all import."""
    script = ("import importlib, json, sys\n"
              "sys.path[:0] = json.loads(sys.argv[1])\n"
              "failed = {}\n"
              "for name in json.loads(sys.argv[2]):\n"
              "    try:\n"
              "        importlib.import_module(name)\n"
              "    except BaseException as error:\n"
              "        failed[name] = f'{type(error).__name__}: {error}'\n"
              "print(json.dumps(failed))\n")
    command = [*python, "-I", "-c", script, json.dumps([str(path) for path in extra_path]), json.dumps(list(modules))]
    done = subprocess.run(command, cwd=cwd, stdin=subprocess.DEVNULL, capture_output=True, text=True, check=False,
                          env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}, timeout=timeout_s)
    if done.returncode != 0 or not done.stdout.strip():
        raise RuntimeError((done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1])
    return json.loads(done.stdout.strip().splitlines()[-1])


def probe_targets(python: list[str], targets: list[str], *, extra_path: list[Path] = (), cwd: Path | None = None,
                  timeout_s: float = 300) -> dict[str, str]:
    """``{"module:callable": why}`` for each target that does not import or is not callable under ``python`` (a command
    prefix running the driver's own interpreter, isolated with -I); {} = all resolve. Nothing is called."""
    script = ("import importlib, json, sys\n"
              "sys.path[:0] = json.loads(sys.argv[1])\n"
              "failed = {}\n"
              "for target in json.loads(sys.argv[2]):\n"
              "    module, _, qualname = target.partition(':')\n"
              "    try:\n"
              "        value = importlib.import_module(module)\n"
              "        for part in qualname.split('.'):\n"
              "            value = getattr(value, part)\n"
              "        if not callable(value):\n"
              "            failed[target] = f'{type(value).__name__} is not callable'\n"
              "    except BaseException as error:\n"
              "        failed[target] = f'{type(error).__name__}: {error}'\n"
              "print(json.dumps(failed))\n")
    command = [*python, "-I", "-c", script, json.dumps([str(path) for path in extra_path]), json.dumps(list(targets))]
    done = subprocess.run(command, cwd=cwd, stdin=subprocess.DEVNULL, capture_output=True, text=True, check=False,
                          env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}, timeout=timeout_s)
    if done.returncode != 0 or not done.stdout.strip():
        raise RuntimeError((done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1])
    return json.loads(done.stdout.strip().splitlines()[-1])


def read_targets(repo: Path, targets: list[str]) -> dict[str, str]:
    """Which part / owner targets do not resolve in the driver's env, behind the no-device sandbox (as the rulers run)."""
    return probe_targets([*NO_DEVICE, "uv", "run", "--project", str(repo), "--frozen", "python"], targets, cwd=repo)


def read_modules(repo: Path, modules: list[str]) -> dict[str, str]:
    """Which owner-free utility modules do not import in the driver's env, behind the no-device sandbox (as the rulers run).
    WHY the sandbox: a vendor-tool module may open a device at import; the gate must never touch hardware."""
    return probe_modules([*NO_DEVICE, "uv", "run", "--project", str(repo), "--frozen", "python"], modules, cwd=repo)


def read_discovery(repo: Path) -> dict | None:
    """The driver's own discovery.MATCHES, read in ITS env behind the no-device sandbox (like the ruler runs)."""
    package = _package(repo)
    if package is None:
        return None
    # WHY uv run --frozen in the driver's project: its MATCHES are robot_msgs values of ITS robot_msgs; --frozen never
    # re-resolves the lock (the same command the rulers run with).
    return probe_discovery([*NO_DEVICE, "uv", "run", "--project", str(repo), "--frozen", "python"], package, cwd=repo)


def agreement(declared: list[Match], discovered: dict) -> list[str]:
    """How robot-driver.toml's matches and the driver's discovery.MATCHES disagree ([] = they agree)."""
    from robot_msgs.control import matches, parse_address_key  # noqa: PLC0415

    problems = []

    def covers(pattern: str, found: str) -> bool:
        try:
            return matches(parse_address_key(pattern), parse_address_key(found))
        except ValueError:
            return pattern == found

    keys = [match.expanded_key for match in declared]
    for found in discovered.get("patterns", []):
        if not any(covers(key, found) for key in keys):
            problems.append(f"discovery.MATCHES claims {found!r}; robot-driver.toml has no [[driver.match]] for it")
    for match in declared:
        if not any(covers(match.expanded_key, found) for found in discovered.get("patterns", [])):
            problems.append(f"robot-driver.toml claims {match.key!r}; discovery.MATCHES does not")
    for key, wanted in (discovered.get("strings") or {}).items():
        wanted_lower = {str(text).lower() for text in wanted}
        for match in (m for m in declared if covers(m.expanded_key, key) or m.expanded_key == key):
            said = {text.lower() for text in (match.product, match.manufacturer) if text}
            if not said & wanted_lower:
                problems.append(f"discovery.MATCH_STRINGS wants {sorted(wanted)} for {key!r}; robot-driver.toml's match "
                                f"says {sorted(said) or 'no string'}")
    return problems


def plug_replay(repo: Path, declarations: list[Declaration], roots: list[Path]) -> tuple[list[PlugResult], list[str]]:
    """Replay each recorded device of `repo` (tests/data/plugged/*/) against every registered driver: exactly this repo's
    driver must claim it, strongly, and a stranger with the same ids but other strings must not be claimed by it."""
    names = {declaration.name for declaration in declarations}
    usb = [match for declaration in declarations for match in declaration.matches if match.transport == "usb"]
    folders = devices.recorded(repo)
    problems: list[str] = []
    if usb and not folders:
        problems.append(f"no recorded device under {Path(repo) / 'tests/data/plugged'}: plug one in and run "
                        f"`robot-drivers add {repo} --from-device <port>` (it records the sysfs files for this replay)")
    resolved = Path(repo).resolve()
    others = [other for other in discover(roots or [])
              if other.name not in names and other.repo.resolve() != resolved]
    results = []
    for folder in folders:
        try:
            device = devices.read_usb(folder)
        except ValueError as error:
            problems.append(f"recorded device {folder.name}: {error}")
            continue
        claims = {d.name: found for d in [*declarations, *others] if (found := devices.best_claim(d.matches, device))}
        own = {name: found for name, found in claims.items() if name in names}
        strangers = [name for name in names
                     if devices.best_claim(next(d for d in declarations if d.name == name).matches,
                                           devices.stranger(device))]
        strength = None
        if not own:
            problems.append(f"recorded device {folder.name} ({device.key}, {device.manufacturer!r} {device.product!r}) "
                            f"is not claimed by {sorted(names)}")
        else:
            strength = devices.STRONG if any(c.strength == devices.STRONG for c in own.values()) else devices.WEAK
            if strength != devices.STRONG:
                problems.append(f"recorded device {folder.name} is claimed only weakly ("
                                + ", ".join(f"{n}: {c.how}" for n, c in own.items()) + ")")
        if len(claims) > 1:
            problems.append(f"recorded device {folder.name} is claimed by {len(claims)} drivers, not exactly one: "
                            + ", ".join(f"{n} ({c.how}, {c.match.key})" for n, c in sorted(claims.items())))
        if strangers:
            problems.append(f"a stranger with {folder.name}'s ids ({device.vendor_id:04x}:{device.product_id:04x}) and "
                            f"other strings is claimed by {strangers}: the match does not narrow by string")
        results.append(PlugResult(folder.name, device.key, strength, sorted(claims), bool(strangers)))
    return results, problems


def check(repo: Path, *, roots: list[Path] | None = None, discovery=None, modules=None, resolver=None) -> CheckResult:
    """The gate for one driver repo: schema, USB strings, match contracts, owner-free utility modules importing in the
    driver's env, agreement with its discovery.MATCHES, and the plug-in replay."""
    repo = Path(repo)
    result = CheckResult(repo)
    declarations, problems = strict_load(repo)
    result.declarations, result.problems = declarations, problems
    if not declarations:
        return result
    declared = [match for declaration in declarations for match in declaration.matches]
    try:
        found = (discovery or read_discovery)(repo)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        found, result.discovery = None, "unreadable"
        result.problems.append(f"discovery.MATCHES could not be read in the driver's env: {error}")
    if found is None:
        result.discovery = result.discovery or "no discovery.MATCHES"
    else:
        disagree = agreement(declared, found)
        result.discovery = "disagrees" if disagree else "agrees"
        result.problems += disagree
    wanted = sorted({u.module for d in declarations for u in d.utilities if u.module and not u.needs_owner})
    if wanted:
        try:
            failed = (modules or read_modules)(repo, wanted)
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            failed = {name: f"could not run the import check in the driver's env: {error}" for name in wanted}
        result.problems += [f"owner-free utility module {name!r} does not import in the driver's env: {why}"
                            for name, why in sorted(failed.items())]
    # WHY in the driver's env, behind the no-device sandbox (PEP 0006): the part / owner is imported where it will run,
    # and importing a vendor SDK must never reach hardware from the gate
    targets = sorted({t for d in declarations for m in d.matches for t in (m.part, m.owner)
                      if t and devices.TARGET.match(t)})
    if targets:
        try:
            unresolved = (resolver or read_targets)(repo, targets)
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            unresolved = {name: f"could not run the check in the driver's env: {error}" for name in targets}
        result.problems += [f"{'owner' if any(m.owner == name for d in declarations for m in d.matches) else 'part'} "
                            f"{name!r} does not resolve to a callable in the driver's env: {why}"
                            for name, why in sorted(unresolved.items())]
    result.plugged, plug_problems = plug_replay(repo, declarations, roots if roots is not None else [Path.home()])
    result.problems += plug_problems
    return result


def plug_cell(declaration: Declaration, *, roots: list[Path] | None = None) -> Cell:
    """The D-plug rung of one driver: its repo's plug-in replay (hardware-free)."""
    if not declaration.matches:
        return Cell("not declared")
    if not any(match.transport == "usb" for match in declaration.matches):
        return Cell("skip", ["claims no USB device: nothing to plug in"])
    try:
        siblings = load(declaration.repo)
    except (OSError, tomllib.TOMLDecodeError, KeyError, TypeError):
        siblings = [declaration]
    results, problems = plug_replay(declaration.repo, siblings, roots if roots is not None else [Path.home()])
    if problems:
        return Cell("fail", problems, passed=len(results) - len(problems), failed=len(problems))
    return Cell("pass", [], passed=len(results))


def summary_line(result: CheckResult) -> str:
    count = sum(len(d.matches) for d in result.declarations)
    schema = result.declarations[0].schema if result.declarations else "?"
    strong = sum(1 for item in result.plugged if item.strength == devices.STRONG and len(item.claimed_by) == 1)
    names = ", ".join(d.name for d in result.declarations) or result.repo.name
    plugged = (f"plugged {strong}/{len(result.plugged)} strong, strangers refused" if result.plugged
               else "no USB device to replay")
    return (f"{'PASS' if result.ok else 'FAIL'} {names}  {result.repo}  ({schema} · {count} match"
            f"{'es' if count != 1 else ''} · discovery {result.discovery or 'n/a'} · {plugged})")


# ----- `robot-drivers add` (udevadm info -a -> a rule) and `match` (udevadm test) ---------------------------------------
_DRIVER_HEADER = re.compile(r"^\s*\[\[driver\]\]\s*(#.*)?$")
_SCHEMA_LINE = re.compile(r'^schema[ \t]*=[ \t]*"robot-driver/1"[ \t]*$', re.MULTILINE)


def add(repo: Path, spec: str, *, sysfs_root: str | Path = "/", driver: str | None = None) -> tuple[str, list[Path], str]:
    """Write a `[[driver.match]]` for the plugged device `spec` into `repo`'s robot-driver.toml (merging: an existing
    claim is left alone) and record its sysfs files for the replay. → (diff, files written, one-line message)."""
    repo = Path(repo)
    path = repo / DECLARATION
    if not path.is_file():
        raise ValueError(f"no {DECLARATION} in {repo}: write its [[driver]] first (docs/how-to/add-a-device.md)")
    before = path.read_text(encoding="utf-8")
    declarations = load(repo)
    if not declarations:
        raise ValueError(f"{path} declares no [[driver]] to add a match to")
    if driver is None and len(declarations) > 1:
        raise ValueError(f"{path} declares {len(declarations)} drivers ({[d.name for d in declarations]}): pass --driver")
    target_index = 0 if driver is None else next((i for i, d in enumerate(declarations) if d.name == driver), None)
    if target_index is None:
        raise ValueError(f"no [[driver]] named {driver!r} in {path}")
    target = declarations[target_index]
    folder, net_key = devices.resolve(spec, sysfs_root)
    written: list[Path] = []
    if folder is not None:
        device = devices.read_usb(folder)
        match = Match(f"usb:{device.vendor_id:04x}:{device.product_id:04x}", manufacturer=device.manufacturer or None,
                      product=device.product or None)
        existing = devices.best_claim(target.matches, device)
        written = devices.record(folder, repo / "tests" / "data" / "plugged" / devices.fixture_name(device))
        what = f"{device.key} ({device.manufacturer} {device.product})".strip()
    else:
        device, match = None, Match(net_key)
        existing = next((m for m in target.matches if m.key == net_key), None)
        what = net_key
    if existing is not None and (device is None or existing.strength == devices.STRONG):
        how = existing.how if device is not None else "the same key"
        return "", written, f"{target.name} already claims {what} ({how}); {DECLARATION} unchanged"
    lines = before.splitlines(keepends=True)
    headers = [i for i, line in enumerate(lines) if _DRIVER_HEADER.match(line)]
    insert_at = headers[target_index + 1] if target_index + 1 < len(headers) else len(lines)
    while insert_at > 0 and insert_at < len(lines) and lines[insert_at - 1].lstrip().startswith("#"):
        insert_at -= 1  # WHY: a comment right above the next [[driver]] belongs to it
    block = match.as_toml()
    head = "".join(lines[:insert_at])
    if head and not head.endswith("\n"):
        head += "\n"
    if head and not head.endswith("\n\n"):
        head += "\n"
    tail = "".join(lines[insert_at:])
    after = head + block + ("\n" + tail if tail else "")
    after = _SCHEMA_LINE.sub('schema = "robot-driver/2"', after)
    if not re.search(r"^schema\s*=", after, re.MULTILINE):
        after = 'schema = "robot-driver/2"\n' + after
    tomllib.loads(after)  # never write a file that does not parse
    path.write_text(after, encoding="utf-8")
    diff = "".join(difflib.unified_diff(before.splitlines(keepends=True), after.splitlines(keepends=True),
                                        fromfile=f"a/{DECLARATION}", tofile=f"b/{DECLARATION}"))
    strings = [name for name in ("manufacturer", "product") if getattr(match, name)]
    return diff, written, f"{target.name} now claims {what} by {match.key}" + (
        f" with its {' + '.join(strings)} string{'s' if len(strings) > 1 else ''}" if strings else "")


def match_rows(specs: list[str], *, sysfs_root: str | Path = "/", roots: list[Path] | None = None,
               declarations: list[Declaration] | None = None) -> list[dict]:
    """Which registered driver claims each device (`specs`: ports, /dev nodes, interfaces or recorded folders; none = every
    USB device plugged in now), and how strongly. Read-only: sysfs files and robot-driver.toml files."""
    if declarations is None:
        declarations = discover(roots if roots is not None else [Path.home()])
    folders = []
    for spec in specs or []:
        if Path(spec).is_dir() and devices.is_usb_device(Path(spec)):
            folders.append(Path(spec))
        else:
            folder, _key = devices.resolve(spec, sysfs_root)
            if folder is not None:
                folders.append(folder)
    if not specs:
        folders = devices.plugged_usb(sysfs_root)
    rows = []
    for folder in folders:
        device = devices.read_usb(folder)
        claims = [{"driver": d.name, "strength": found.strength, "how": found.how, "match": found.match.key}
                  for d in declarations if (found := devices.best_claim(d.matches, device))]
        rows.append({"device": folder.name if devices.PORT_NAME.match(folder.name) else str(folder), "key": device.key,
                     "manufacturer": device.manufacturer, "product": device.product,
                     "claims": sorted(claims, key=lambda c: c["driver"])})
    return rows


def match_text(rows: list[dict]) -> str:
    lines = []
    for row in rows:
        lines.append(f"{row['device']}  {row['key']}  {row['manufacturer']} {row['product']}".rstrip())
        if not row["claims"]:
            lines.append("    unclaimed")
        for claim in row["claims"]:
            mark = "" if claim["strength"] == devices.STRONG else "  ▲ weak: other devices use this id"
            lines.append(f"    -> {claim['driver']}  {claim['strength']}  {claim['how']}  ({claim['match']}){mark}")
        if len(row["claims"]) > 1:
            lines.append(f"    ▲ claimed by {len(row['claims'])} drivers")
    return "\n".join(lines) if lines else "no USB device plugged in"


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
    roots_help = "folders whose */robot-driver.toml are read (default: ~)"
    status = sub.add_parser("status", help="every declared driver's D-ladder (from the ledger, or --run)")
    status.add_argument("--run", action="store_true", help="run every driver's rulers now and rewrite the ledger")
    status.add_argument("--roots", nargs="*", type=Path, default=[Path.home()], help=roots_help)
    status.add_argument("--hardware-off", metavar="UNTIL", default=None,
                        help="the rig is off: a skipped hardware rung reads 'hardware off (UNTIL)'")
    status.add_argument("--hardware", action="store_true",
                        help="D0: run each driver's examples/00_vendor_only.py on its claimed devices plugged in now "
                             "(same as ROBOT_DRIVERS_HARDWARE=1; never a device another process holds)")
    status.add_argument("--json", action="store_true", help="print the ledger as JSON")
    status.add_argument("--ledger", type=Path, default=LEDGER)
    gate = sub.add_parser("check", help="THE GATE: validate driver repos' robot-driver.toml (exit 1 on red)")
    gate.add_argument("repos", nargs="*", type=Path, help="driver repos (default: every registered one)")
    gate.add_argument("--roots", nargs="*", type=Path, default=[Path.home()], help=roots_help)
    gate.add_argument("--json", action="store_true")
    adder = sub.add_parser("add", help="write a [[driver.match]] for a plugged device (reads sysfs only)")
    adder.add_argument("repo", type=Path)
    adder.add_argument("--from-device", required=True, metavar="DEVICE",
                       help="a USB port path (1-3), a /dev node (/dev/ttyACM0) or a network interface (can0)")
    adder.add_argument("--driver", help="which [[driver]] of the repo (when it declares several)")
    adder.add_argument("--sysfs-root", type=Path, default=Path("/"), help=argparse.SUPPRESS)
    matcher = sub.add_parser("match", help="which driver claims each plugged device, and how strongly (read-only)")
    matcher.add_argument("devices", nargs="*", help="ports, /dev nodes, interfaces or recorded folders (default: all USB)")
    matcher.add_argument("--roots", nargs="*", type=Path, default=None,
                         help="folders whose */robot-driver.toml are read (default: the deployed drivers, "
                              "robot-drivers deploy; ~ when none is deployed)")
    matcher.add_argument("--json", action="store_true")
    matcher.add_argument("--sysfs-root", type=Path, default=Path("/"), help=argparse.SUPPRESS)
    # WHY two names: `descriptions` since the description rename (2026-12-11); `contracts` kept for CI and RobotDx docs
    for command, what in (("descriptions", "the driver descriptions robot_drivers/driver_descriptions.json"),
                          ("contracts", "the same as `descriptions` (its name before the rename)")):
        catalog_command = sub.add_parser(command, help=f"{what}: --check or --write")
        mode = catalog_command.add_mutually_exclusive_group(required=True)
        mode.add_argument("--check", action="store_true", help="exit 1 when the committed file does not equal the code")
        mode.add_argument("--write", action="store_true", help="regenerate it from robot_drivers.CONTRACTS")
        catalog_command.add_argument("--path", type=Path, default=None, help=argparse.SUPPRESS)
    from robot_drivers import launcher  # noqa: PLC0415

    launcher.add_commands(sub)  # PEP 0006: install-rules, deploy (start / stop / status: `lk`, like_keras A79)
    args = parser.parse_args(argv)
    if args.command in ("install-rules", "deploy"):
        return launcher.run_command(args)
    if args.command in ("descriptions", "contracts"):
        from robot_drivers import catalog  # noqa: PLC0415

        path = args.path or catalog.PATH
        if args.write:
            changed = catalog.write(path)
            print(f"{'wrote' if changed else 'unchanged'} {path}")
            return 0
        problems = catalog.check(path)
        print("\n".join(problems) if problems else f"PASS {path} equals the driver types in code")
        return 1 if problems else 0
    if args.command == "check":
        repos = args.repos or declared_repos(args.roots)
        results = [check(repo, roots=args.roots) for repo in repos]
        if args.json:
            print(json.dumps([{"repo": str(r.repo), "ok": r.ok, "problems": r.problems, "discovery": r.discovery,
                               "drivers": [d.name for d in r.declarations],
                               "plugged": [asdict(p) for p in r.plugged]} for r in results], indent=2))
        else:
            for result in results:
                print(summary_line(result))
                for problem in result.problems:
                    print(f"  - {problem}")
            print(f"\n{sum(r.ok for r in results)}/{len(results)} driver repos pass the gate")
        # WHY in the gate: RobotDx reads this file instead of importing robot_drivers; a stale one shows stale pages.
        from robot_drivers import catalog  # noqa: PLC0415

        stale = catalog.check()
        for problem in stale:
            print(f"FAIL {problem}")
        return 0 if results and all(r.ok for r in results) and not stale else 1
    if args.command == "add":
        try:
            diff, written, message = add(args.repo, args.from_device, sysfs_root=args.sysfs_root, driver=args.driver)
        except ValueError as error:
            print(f"robot-drivers add: {error}", file=sys.stderr)
            return 1
        print(diff or f"(no change to {args.repo / DECLARATION})")
        if written:
            print(f"recorded {len(written)} sysfs attribute files in {written[0].parent} (the D-plug replay)")
        print(message)
        print(f"next: robot-drivers check {args.repo}")
        return 0
    if args.command == "match":
        try:
            declarations = None
            if args.roots is None:  # WHY the deployment by default (PEP 0006 "deploy"): what the launcher would run
                from robot_drivers import launcher  # noqa: PLC0415

                try:
                    declarations = launcher.declarations()
                except launcher.Refused as refused:
                    print(f"robot-drivers match: {refused}; reading the dev checkouts under ~", file=sys.stderr)
            rows = match_rows(args.devices, sysfs_root=args.sysfs_root, roots=args.roots, declarations=declarations)
        except ValueError as error:
            print(f"robot-drivers match: {error}", file=sys.stderr)
            return 1
        print(json.dumps(rows, indent=2) if args.json else match_text(rows))
        return 0
    if args.run:
        data = collect(args.roots, hardware_off=args.hardware_off, ledger=args.ledger, hardware=args.hardware or None)
    elif args.ledger.is_file():
        data = json.loads(args.ledger.read_text(encoding="utf-8"))
    else:
        print(f"no ledger at {args.ledger}: run `robot-drivers status --run`", file=sys.stderr)
        return 1
    print(json.dumps(data, indent=2) if args.json else table(data))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
