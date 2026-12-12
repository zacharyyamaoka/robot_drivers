"""The common optional utilities every driver type shares: `startup` and `open_console` (the per-type extras, a servo's
`clear_faults` or a bus's `scan_ids`, are `@utility(optional=True)` methods on their protocol).

    from robot_drivers import Console, GenericCanBusDriver, auto_startup

    bus = GenericCanBusDriver("can0", devices={1: servo_1, 2: servo_2},
                              console=Console("tview", ("tview", "-t", "{ids}", "--fdcanusb", "{port}")))
    bus.startup()          # UtilityResult: check_comms, scan_ids in order; values: steps / ran / skipped / changed
    auto_startup(bus)      # what a launcher runs unasked: only the query steps, unless the deployment opts in
    bus.open_console()     # tview -t 1,2 --fdcanusb <port>, detached; values: pid, command

- **startup** (docs/research/driver-utilities-2026-12-11.md §c): the driver's `STARTUP_STEPS`, its own utilities in
  order, declared as data. Idempotent: each step that wrote reports `changed`, and a second run reports none. Never
  moves: a `moves` step refuses the whole run before any step runs (calibration, gripper activation and homing stay a
  person's click). A person's `startup` runs its `query` and `changes` steps; `auto_startup`, what runs with nobody
  there, runs only the `query` ones unless the deployment opts in (`opt_in=True`), mirroring ros2_control's
  on_configure (comms) before on_activate (power).
- **open_console** (§d): the maker's own viewer, declared as data on the driver, `Console(tool, argv)`; `{name}` style
  placeholders are filled from `console_fields()` (the driver's name; on a bus its answering `{ids}` and `{port}`).
  Side effect `interrupts`: the tool holds the port. Its title names the tool, "Open console (tview)".

`StandardUtilities` is the mixin a `PartBase` driver puts first in its bases to offer both: `startup()` always,
`open_console()` when it has a `console`. Every `Generic<Type>Driver` has it.
"""

from __future__ import annotations

import shlex
import string
import subprocess
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, ClassVar

from robot_models.interfaces.core import Utility, UtilityResult

from robot_drivers.driver_type import OPEN_CONSOLE, STARTUP

PERSON_STARTUP = ("query", "changes")
"""The side effects a person's `startup` runs (never `moves`; an `interrupts` step is skipped and reported)."""
AUTOMATIC_STARTUP = ("query",)
"""The side effects `auto_startup` runs when the deployment has not opted in."""


@dataclass(frozen=True)
class Console:
    """A maker's viewer as data: `tool` names it in the title, `argv` is the command with `{field}` placeholders."""

    tool: str
    argv: tuple[str, ...]

    def __post_init__(self) -> None:
        if not self.tool or not self.argv:
            raise ValueError("a Console names its tool and the command that opens it")
        object.__setattr__(self, "argv", tuple(str(part) for part in self.argv))

    @property
    def title(self) -> str:
        return f"{OPEN_CONSOLE.title} ({self.tool})"

    def utility(self) -> Utility:
        return Utility(OPEN_CONSOLE.name, self.title, OPEN_CONSOLE.summary, OPEN_CONSOLE.side_effect)

    def fields(self) -> tuple[str, ...]:
        """The placeholders the command needs, in order of first use."""
        names: list[str] = []
        for part in self.argv:
            for _, field, _, _ in string.Formatter().parse(part):
                if field and field not in names:
                    names.append(field)
        return tuple(names)

    def command(self, fields: Mapping[str, Any]) -> tuple[str, ...]:
        """`argv` with every placeholder filled; a KeyError naming the ones `fields` lacks."""
        missing = [name for name in self.fields() if name not in fields]
        if missing:
            raise KeyError(f"console {self.tool!r} needs {missing}; the driver knows {sorted(fields)}")
        return tuple(part.format(**fields) for part in self.argv)


def startup_values(part: Any, steps: Sequence[str], *, allow: Sequence[str] = PERSON_STARTUP) -> dict[str, Any]:
    """Run `steps` (utility names `part` offers) in order: the ones whose side effect is in `allow`; the rest skipped.
    Refuses (ValueError, before any step runs) a step that moves, `startup` itself, or one `part` does not offer; a
    failed step stops the run (RuntimeError). Returns plain values: steps, ran, skipped (comma-joined) and `changed`, the
    number of steps that reported writing something."""
    offered = {utility.name: utility for utility in part.utilities()}
    for step in steps:
        if step == STARTUP.name:
            raise ValueError("startup cannot be one of its own steps")
        if step not in offered:
            raise ValueError(f"startup step {step!r} is not a utility {part.name!r} offers ({sorted(offered)})")
        if offered[step].side_effect == "moves":
            raise ValueError(f"startup never moves: step {step!r} moves (a person runs it, never startup)")
    ran: list[str] = []
    skipped: list[str] = []
    changed = 0
    for step in steps:
        if offered[step].side_effect not in allow:
            skipped.append(step)
            continue
        result = part.run(step)
        if not result.ok:
            raise RuntimeError(f"startup step {step!r} failed: {result.message}")
        ran.append(step)
        changed += int(bool(result.values.get("changed", False)))
    return {"steps": ",".join(steps), "ran": ",".join(ran), "skipped": ",".join(skipped), "changed": changed}


def auto_startup(part: Any, *, opt_in: bool = False) -> UtilityResult:
    """What runs with nobody there (a launcher bringing a device up): the part's startup steps that only query, or all
    of them (its `startup`) when the deployment opts in. Never moves either way."""
    steps = tuple(getattr(part, "STARTUP_STEPS", ("check_comms",)))
    try:
        values = startup_values(part, steps, allow=PERSON_STARTUP if opt_in else AUTOMATIC_STARTUP)
    except (ValueError, RuntimeError) as error:
        return UtilityResult(STARTUP.name, False, str(error))
    return UtilityResult(STARTUP.name, True, f"{STARTUP.title}: done", values=values)


class StandardUtilities:
    """Mixin, first in a `PartBase` driver's bases: offers `startup` (its `STARTUP_STEPS`) and, with a `console`,
    `open_console`. Override `console_fields()` to fill the console's placeholders from what the driver knows."""

    STARTUP_STEPS: ClassVar[tuple[str, ...]] = ("check_comms",)
    console: Console | None = None

    def utilities(self) -> tuple[Utility, ...]:
        offered = tuple(super().utilities())  # type: ignore[misc]
        names = {utility.name for utility in offered}
        extra: list[Utility] = []
        if STARTUP.name not in names:
            extra.append(self._startup_utility(offered))
        if self.console is not None and OPEN_CONSOLE.name not in names:
            extra.append(self.console.utility())
        return offered + tuple(extra)

    def _startup_utility(self, offered: tuple[Utility, ...]) -> Utility:
        # WHY its own side effect: a startup of query steps is a query (RobotDx may run it unasked); one that may write
        # is `changes`, startup's ceiling.
        effects = {utility.name: utility.side_effect for utility in offered}
        writes = any(effects.get(step, "query") != "query" for step in self.STARTUP_STEPS)
        summary = (f"bring it up: {', '.join(self.STARTUP_STEPS)}, in order; idempotent, a second run writes nothing; "
                   "never moves")
        return Utility(STARTUP.name, STARTUP.title, summary, "changes" if writes else "query")

    def startup(self) -> UtilityResult:
        return self.run(STARTUP.name)  # type: ignore[attr-defined]

    def open_console(self) -> UtilityResult:
        return self.run(OPEN_CONSOLE.name)  # type: ignore[attr-defined]

    def console_fields(self) -> dict[str, Any]:
        return {"name": self.name}  # type: ignore[attr-defined]

    def _startup(self) -> dict[str, Any]:
        return startup_values(self, self.STARTUP_STEPS)

    def _open_console(self) -> dict[str, Any]:
        if self.console is None:
            raise RuntimeError(f"{self.name!r} declares no console")  # type: ignore[attr-defined]
        argv = self.console.command(self.console_fields())
        # WHY detached (its own session, no pipes): the viewer outlives this call and never blocks the driver
        process = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,  # noqa: S603
                                   stderr=subprocess.DEVNULL, start_new_session=True)
        self.__dict__.setdefault("_consoles", []).append(process)  # WHY kept: no "still running" warning at GC
        return {"pid": process.pid, "command": shlex.join(argv), "tool": self.console.tool}


__all__ = ["AUTOMATIC_STARTUP", "PERSON_STARTUP", "Console", "StandardUtilities", "auto_startup", "startup_values"]
