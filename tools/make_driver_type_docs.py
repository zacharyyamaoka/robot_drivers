"""Write the Reference › Driver types pages: one page per part type, generated from its protocol and its stock driver.

    python tools/make_driver_type_docs.py            # write every page whose text changed
    python tools/make_driver_type_docs.py --check    # name each stale or missing page and exit 1; writes nothing

Each page (docs/reference/types/<key>.md) is read off the code, never hand-kept:

- the protocol's own lines at the top (and any robot_drivers protocol it extends: `CameraDriver`, `ReaderUtilities`),
  pulled in at build time with pymdownx.snippets, so every command and robot_msgs type is visible at a glance;
- the calls at a glance (the protocol's calls with their typed argument and return, plus robot_models' `Part` calls);
- the three messages (`read()`'s return, `command()`'s argument, the settings) with the settings fields;
- the standard utilities (`@utility` methods: name, title, side effect, summary);
- the conformance suite: every check, what it asserts, its source line, and what the stock `Generic…Driver` got when
  this script ran it (`robot_drivers.check`); the type's own read and command rules as Source tabs;
- the mkdocstrings API blocks for the protocol and the stock driver.

Plus docs/reference/types/index.md, the table of every type. tests/test_driver_type_docs.py fails while a page is
stale, so the pages cannot drift from the code (a renamed setting, a new utility, a generic driver that regressed).

WHY generated (Zach, 2026-12-11: "they are super thin. please ... build out the docs properly"; AGENTS.md "reference/
(generated from docstrings — write docstrings, not pages)"): sixteen protocols, each with its own messages, utilities and
conformance verdict, are facts the code already holds; a hand-written page would be wrong after the next rename.
WHY Table | Source tabs and L-number links: AGENTS.md "Docs: rendered view first, the real source one click away"
(robot_models tools/make_type_docs.py is the reference implementation).
"""

from __future__ import annotations

import argparse
import dataclasses
import importlib
import inspect
import sys
import typing
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
# WHY this checkout's src first: a worktree documents its own code, never an editable install of another checkout.
sys.path.insert(0, str(ROOT / "src"))

import robot_drivers  # noqa: E402
from robot_drivers import conformance  # noqa: E402
from robot_drivers.driver_type import optional_utilities_of, utilities_of  # noqa: E402
from robot_models.interfaces.core import Part  # noqa: E402

OUT = ROOT / "docs" / "reference" / "types"
GITHUB = "https://github.com/zacharyyamaoka/robot_drivers/blob/main/"

# The order a reader meets the types in: the actuators, the cameras, the sensors, the bus and switch, the computer.
ORDER = ("servo", "gripper", "conveyor", "camera/rgb", "camera/rgbd", "camera/hyperspectral", "encoder", "can_bus",
         "switch/light", "compute", "cpu", "memory", "gpu", "fan", "disk", "network_interface")

TITLES = {
    "servo": "Servo", "gripper": "Gripper", "conveyor": "Conveyor", "camera/rgb": "RGB camera",
    "camera/rgbd": "RGB-D camera", "camera/hyperspectral": "Hyperspectral camera", "encoder": "Encoder",
    "can_bus": "CAN bus", "switch/light": "Switch (light)", "compute": "Computer", "cpu": "CPU", "memory": "Memory",
    "gpu": "GPU", "fan": "Fan", "disk": "Disk", "network_interface": "Network interface",
}

# What each conformance check asserts, in a reader's words. WHY a table here and not the checks' docstrings: most
# checks have none and src/ is another lane's while the API moves (2026-12-11); `pages()` raises on a check missing
# from this table, so a new check cannot ship undocumented.
CHECK_SUMMARY = {
    "surface": "an instance of the protocol; `name` a non-empty str, `simulated` a bool, `kind` the contract's; a "
               "sensor has no `command()`",
    "no_threads": "read, status, diagnostics, settings and `check_comms` leave no thread running",
    "utilities": "`utilities()` is a tuple of `Utility`, names unique, every standard utility of the type offered",
    "lifecycle": "fresh: initialization or operational; after a read: operational; after `close()`: offline; a second "
                 "close is harmless",
    "diagnostics": "a `DiagnosticRecord` whose path is the part's name, whose mode is `status()`, level ok when healthy",
    "read": "two reads return the contract's read type, pass the type's read rule (below), stamps finite and never "
            "going backwards",
    "camera_info": "cameras only: `camera_info()` is a `CameraInfo` whose size matches the frame",
    "command": "actuators only: the type's command rule (below), and a command naming another part refused with "
               "ValueError",
    "twin_model": "twins only (a servo, a camera): commanded through the outside (a 5.7° step, a doubled exposure), the "
                  "robot_models model INSIDE the twin (`model`, read through the inner contract) is what moved or "
                  "rendered, and `read()` reads it; a part with no `model` is n/a",
    "settings": "`settings()` is the contract's settings type with at least one supported field",
    "configure": "a change reads back as set, `settings()` agrees, and nothing it was not asked to change moved",
    "configure_refuses": "an empty change is a ValueError, a non-settings value a TypeError, an unsupported or "
                         "out-of-range one a ValueError; nothing changes",
    "check_comms": "`run(\"check_comms\")` answers ok",
    "unknown_utility": "`run()` of a utility the part does not offer raises KeyError",
    "dry_run": "every utility that is not a query dry-runs ok and changes nothing: settings, status, position",
    "reset": "runs `reboot`: the part comes back at its initial settings, online and reading",
    "identify": "`identify` answers ok; a servo ends within 1 deg of where it started",
    "encoder_zero": "encoders only: moving `zero_offset` by +5.7° (0.1 rad) moves the reading by -5.7° (-0.1 rad)",
}

# Types that have a richer stock driver story: extra API blocks shown on their page.
EXTRA_API = {"servo": ("robot_drivers.twin.ServoTwin", "robot_drivers.foc.FocDriver",
                       "robot_drivers.generic.GenericFOCDriver")}

# The twin protocol of a type with an inner seam (robot_drivers.twin.TWINS), by part type.
TWIN_NOTE = {
    "servo": "`ServoTwin(ServoDriver)` adds `model: JointModel`: a servo driver whose inside is a robot_models joint. "
             "`GenericServoDriver` is one (the servo ladder's M0 joint by default, `model=` for your own physics), as "
             "is every `FocDriver`; `check(ServoTwin, make)` runs this suite and also demands the model, and `twin_model` "
             "checks the model is the one that moves.",
    "camera": "`CameraTwin(CameraDriver)` adds `model: CameraModelPart`: a camera driver that renders through a "
              "robot_models camera model. Every stock camera driver is one; `twin_model` checks the exposure set "
              "through the outside reaches the model and `read()` returns the frame it rendered.",
}


def slug(key: str) -> str:
    return key.replace("/", "-").replace("_", "-")


def repo_path(obj) -> PurePosixPath:
    return PurePosixPath(Path(inspect.getsourcefile(obj)).resolve().relative_to(ROOT).as_posix())


def lines_of(obj) -> tuple[PurePosixPath, int, int]:
    source, first = inspect.getsourcelines(obj)
    return repo_path(obj), first, first + len(source) - 1


def snippet(obj, title: str | None = None) -> list[str]:
    path, first, last = lines_of(obj)
    return [f'```python title="{title or path}" linenums="{first}"', f'--8<-- "{path}:{first}:{last}"', "```"]


def link(obj) -> str:
    path, first, _ = lines_of(obj)
    return f"[L{first}]({GITHUB}{path}#L{first})"


def tabs(*panels: tuple[str, list[str]]) -> list[str]:
    lines: list[str] = []
    for title, body in panels:
        lines += [f'=== "{title}"', ""]
        lines += [f"    {line}" if line.strip() else "" for line in body]
        lines.append("")
    return lines


def public_path(kind) -> str:
    """`robot_msgs.control.ServoState` rather than `robot_msgs.control.servo_state.ServoState`: the import a reader
    types. Falls back to the defining module."""
    if kind is None:
        return "—"
    module = kind.__module__
    parent = module.rsplit(".", 1)[0]
    try:
        if getattr(importlib.import_module(parent), kind.__name__, None) is kind:
            module = parent
    except ImportError:
        pass
    if module.startswith("robot_drivers.") and getattr(robot_drivers, kind.__name__, None) is kind:
        module = "robot_drivers"
    return f"{module}.{kind.__name__}"


def type_text(hint) -> str:
    if hint is None or hint is type(None):
        return "None"
    if isinstance(hint, type):
        return hint.__name__
    return str(hint).replace("typing.", "").replace("robot_models.interfaces.core.", "")


def own_protocols(protocol: type) -> list[type]:
    """The robot_drivers protocols in `protocol`'s MRO, base first (CameraDriver before RgbCameraDriver)."""
    found = [klass for klass in protocol.__mro__
             if klass.__module__.startswith("robot_drivers.") and getattr(klass, "_is_protocol", False)]
    return list(reversed(found))


def calls(protocol: type) -> list[tuple[str, str, str, str]]:
    """(call, takes, returns, declared by) for every protocol member, the type's own first, then `Part`'s."""
    rows = []
    own = own_protocols(protocol)
    seen: set[str] = set()
    for klass in [*reversed(own), Part]:
        members = {**dict.fromkeys(vars(klass).get("__annotations__", {})), **vars(klass)}  # attributes have no value
        for name, member in members.items():
            if name.startswith("_") or name in seen or name not in protocol.__protocol_attrs__:
                continue
            seen.add(name)
            declared = "`Part` (robot_models)" if klass is Part else f"`{klass.__name__}`"
            if not callable(member):
                rows.append((f"`{name}`", "attribute", type_text(typing.get_type_hints(klass).get(name)), declared))
                continue
            hints = typing.get_type_hints(getattr(protocol, name))
            params = [p for p in inspect.signature(member).parameters.values() if p.name != "self"]
            takes = ", ".join(f"{p.name}: {type_text(hints.get(p.name))}" + ("" if p.default is p.empty else f" = {p.default!r}")
                              for p in params) or "—"
            rows.append((f"`{name}()`", takes, type_text(hints.get("return")), declared))
    order = {name: i for i, name in enumerate(("read", "command", "camera_info", "settings", "configure"))}
    rows.sort(key=lambda row: (row[3].startswith("`Part`"), order.get(row[0].strip("`()"), 50)))
    return rows


def settings_rows(settings_type: type) -> list[tuple[str, str, str]]:
    if not dataclasses.is_dataclass(settings_type):
        return []
    hints = typing.get_type_hints(settings_type)
    rows = []
    for field in dataclasses.fields(settings_type):
        if field.name == "header":
            continue
        default = "required" if field.default is dataclasses.MISSING and field.default_factory is dataclasses.MISSING \
            else repr(field.default) if field.default is not dataclasses.MISSING else "factory"
        rows.append((f"`{field.name}`", type_text(hints.get(field.name)).replace("NoneType", "None"), default))
    return rows


def generic_driver(protocol: type) -> type:
    return getattr(robot_drivers, "Generic" + protocol.__name__)


def make_generic(contract) -> typing.Callable[[], object]:
    driver = generic_driver(contract.protocol)
    name = {"servo": "hinge", "gripper": "jaw", "conveyor": "belt", "encoder": "shaft", "can_bus": "can0",
            "switch": "lamps"}.get(contract.part_type, "front" if contract.part_type == "camera" else contract.part_type)
    if contract.part_type == "switch":
        return lambda: driver(name, contract.kind)
    return lambda: driver(name)


def cell(text: str) -> str:
    return text.replace("|", "\\|").replace("\n", " ")


def table(head: list[str], rows: list[tuple]) -> list[str]:
    return ["| " + " | ".join(head) + " |", "|" + "---|" * len(head),
            *("| " + " | ".join(cell(str(c)) for c in row) + " |" for row in rows)]


def type_page(key: str) -> str:
    contract = robot_drivers.CONTRACTS[key]
    protocol = contract.protocol
    driver = generic_driver(protocol)
    title = TITLES[key]
    doc = inspect.getdoc(protocol) or ""
    first_line = doc.split("\n\n")[0].replace("\n", " ") if doc and doc != inspect.getdoc(Part) else ""
    kind = f", kind `{contract.kind}`" if contract.kind else ""
    report = robot_drivers.check(protocol, make_generic(contract), name=driver.__name__)
    out = [
        "<!-- GENERATED by tools/make_driver_type_docs.py from the code: edit the protocol, then run it. -->",
        f"# {title} · `{protocol.__name__}`", "",
        (f"{first_line} " if first_line else "") + f"Contract key `{key}` (part type `{contract.part_type}`{kind}). "
        f"Stock driver: [`{driver.__name__}`](#stock-driver). Conformance on it: **{report}**.", "",
        "## The protocol", "",
        f"The whole contract, as written in `{repo_path(protocol)}`. `@driver_type` reads the `Contract` off this body "
        "(the read type, the command type, the settings type, the `@utility` methods); nothing else declares it.", "",
    ]
    for base in own_protocols(protocol)[:-1]:
        out += [f"It extends `{base.__name__}`, whose calls it inherits:", "", *snippet(base), ""]
    out += [*snippet(protocol), ""]
    out += ["## Calls at a glance", "",
            "Every member a driver of this type must have. The first rows are this type's; the rest are robot_models' "
            "`Part` calls, which every part type shares (and which `PartBase` implements for you).", "",
            *table(["call", "takes", "returns", "declared by"], calls(protocol)), ""]
    out += ["## Messages", "",
            *table(["role", "type", "import"], [
                ("`read()` returns", f"`{contract.read_type.__name__}`", f"`{public_path(contract.read_type)}`"),
                ("`command()` takes", f"`{contract.command_type.__name__}`" if contract.command_type else
                 "— (a sensor: no `command()`)", f"`{public_path(contract.command_type)}`" if contract.command_type else "—"),
                ("`settings()` / `configure()`", f"`{contract.settings_type.__name__}`",
                 f"`{public_path(contract.settings_type)}`"),
            ]), ""]
    rows = settings_rows(contract.settings_type)
    if rows:
        out += [f"`{contract.settings_type.__name__}`'s fields. `configure()` takes a partial value: the fields left "
                "`None` are not changed; a field the device reads as `None` is one it does not support.", "",
                *table(["field", "type", "default"], rows), ""]
    utilities = utilities_of(protocol)
    out += ["## Utilities", "",
            "Each is a method on the protocol and a `run(name)` entry: `driver.reboot()` is `driver.run(\"reboot\")`; "
            "`run(name, dry_run=True)` says what it would do and does nothing. RobotDx and the like_keras components call "
            "`run()`. The side effect is what a person is warned about before it runs: `query` reads only, `changes` "
            "writes settings or state, `interrupts` drops the stream, `moves` moves the part.", "",
            *table(["method", "title", "side effect", "summary"],
                   [(f"`{u.name}()`", u.title, f"`{u.side_effect}`", u.summary) for u in utilities]), ""]
    optional = optional_utilities_of(protocol)
    offered = {u.name: u for u in make_generic(contract)().utilities()}
    out += ["### Optional utilities", "",
            "Declared for the type, never demanded: a driver that offers one is judged on it by the `utilities` check "
            "below (its side effect and title as declared; on a simulated part `startup` twice writes nothing the second "
            "time and `set_zero` reads zero), one that does not is a "
            f"`{protocol.__name__}` all the same. `startup` and `open_console` are common to every type "
            "(`robot_drivers.StandardUtilities`); `open_console` is offered by a driver that declares a "
            "`Console(tool, argv)` and is titled after the tool. Proposed in the "
            "[driver utilities research](../../research/driver-utilities-2026-12-11.md); recorded in PEP 0009.", "",
            *table(["method", "title", "side effect", "summary", f"`{driver.__name__}`"],
                   [(f"`{u.name}()`", u.title, f"`{u.side_effect}`", u.summary,
                     f"offers it (`{offered[u.name].side_effect}`)" if u.name in offered else "—")
                    for u in optional]), ""]
    out += ["## Description", "",
            f"`robot_drivers.describe({protocol.__name__})` returns this type's `DriverDescription`: the protocol "
            "serialized as plain data (part type, kind, the read / command / settings types, the required utilities, the "
            "page). It is what `driver_descriptions.json` ships for RobotDx, which never imports a driver "
            "(`robot-drivers descriptions --check`).", ""]
    twin = TWIN_NOTE.get(contract.part_type)
    if twin:
        out += ["## Twin", "", twin, ""]
    outcomes = {outcome.check: outcome for outcome in report.outcomes}
    check_rows = []
    for check in conformance.checks(contract):
        if check.name not in CHECK_SUMMARY:
            raise KeyError(f"conformance check {check.name!r} has no CHECK_SUMMARY entry in {Path(__file__).name}")
        outcome = outcomes[check.name]
        verdict = {"pass": "✅ pass", "fail": "❌ fail", "n/a": "— n/a"}[outcome.result]
        if outcome.detail:
            verdict += f": {outcome.detail}"
        check_rows.append((f"`{check.name}`", CHECK_SUMMARY[check.name], verdict, link(check.fn)))
    out += ["## Conformance", "",
            f"Every `{protocol.__name__}` is judged by the same {len(check_rows)} checks "
            f"(`robot_drivers.check({protocol.__name__}, make)`, the suite `DriverTests` and the D2 rung run). A check "
            "with nothing to act on for a type or a driver reports **n/a**, never a pass. The last column is what the "
            f"stock `{driver.__name__}` got when these pages were generated.", "",
            *table(["check", "asserts", f"`{driver.__name__}`", "source"], check_rows), ""]
    rules = []
    read_rule = conformance._READ_RULES.get(key)
    if read_rule is not None:
        rules.append(("Read rule", snippet(read_rule)))
    command_rule = conformance._COMMAND_RULES.get(key)
    if command_rule is not None:
        rules.append(("Command rule", snippet(command_rule)))
    if rules:
        out += [f"The rules only a `{key}` gets, from `src/robot_drivers/conformance.py`:", "", *tabs(*rules)]
    out += ["## Stock driver", "",
            f"`{driver.__name__}` connects to nothing real and passes the suite above: the reference every conformance "
            "row is read against, and a stand-in part for a component or skill test.", "",
            "## API", "",
            f"::: {protocol.__module__}.{protocol.__name__}", "    options:", "      show_root_heading: true", "      show_source: false",
            "      heading_level: 3", "",
            f"::: {driver.__module__}.{driver.__name__}", "    options:", "      show_root_heading: true", "      heading_level: 3", ""]
    for path in EXTRA_API.get(key, ()):
        out += [f"::: {path}", "    options:", "      show_root_heading: true", "      heading_level: 3", ""]
    return "\n".join(out).rstrip() + "\n"


def index_page() -> str:
    rows = []
    for key in ORDER:
        contract = robot_drivers.CONTRACTS[key]
        protocol = contract.protocol
        report = robot_drivers.check(protocol, make_generic(contract))
        rows.append((f"[{TITLES[key]}]({slug(key)}.md)", f"`{protocol.__name__}`",
                     f"`{contract.read_type.__name__}`",
                     f"`{contract.command_type.__name__}`" if contract.command_type else "—",
                     f"`{contract.settings_type.__name__}`",
                     ", ".join(f"`{u}`" for u in contract.utilities),
                     f"`{generic_driver(protocol).__name__}`", f"{len(report.passed)} pass, {len(report.na)} n/a, "
                     f"{len(report.failed)} fail"))
    out = [
        "<!-- GENERATED by tools/make_driver_type_docs.py from the code: edit the protocols, then run it. -->",
        "# Driver types", "",
        f"Every part type robot_drivers has an outside for: {len(rows)} protocols, each with a stock generic driver "
        "and the same conformance suite. A page per type shows the protocol's own source, its messages, its utilities "
        "and what its stock driver scores. Generated from the code (`tools/make_driver_type_docs.py`); a test fails "
        "while a page is stale.", "",
        *table(["type", "protocol", "`read()`", "`command()`", "settings", "utilities", "stock driver", "stock score"], rows),
        "",
        "`—` under `command()` marks a sensor: it takes settings, never commands. `FocDriver` is not a part type of its "
        "own: it is a `ServoDriver` with a model slot inside, shown on the [servo page](servo.md).", "",
    ]
    return "\n".join(out)


def pages() -> dict[Path, str]:
    missing = set(robot_drivers.CONTRACTS) - set(ORDER)
    if missing:
        raise KeyError(f"contracts {sorted(missing)} have no place in ORDER / TITLES in {Path(__file__).name}")
    written = {OUT / "index.md": index_page()}
    for key in ORDER:
        written[OUT / f"{slug(key)}.md"] = type_page(key)
    return written


def nav_entries() -> list[str]:
    """The mkdocs.yml nav lines these pages need (the test checks mkdocs.yml lists each one)."""
    return ["reference/types/index.md", *(f"reference/types/{slug(key)}.md" for key in ORDER)]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--check", action="store_true", help="name each stale or missing page and exit 1")
    args = parser.parse_args(argv)
    stale = []
    for path, text in pages().items():
        current = path.read_text(encoding="utf-8") if path.is_file() else None
        if current == text:
            continue
        stale.append(path)
        if not args.check:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")
    for path in stale:
        print(("stale: " if args.check else "wrote: ") + str(path.relative_to(ROOT)))
    return 1 if args.check and stale else 0


if __name__ == "__main__":
    raise SystemExit(main())
