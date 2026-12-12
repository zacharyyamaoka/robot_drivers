"""The host computer's outside: what belongs to the machine itself (its name, board, uptime, load, clock, filesystems),
read-only. Its processor, memory, GPUs, fans, drives and network interfaces are parts of their own, each with its own
contract and page (`interfaces.computer_parts`).

    from robot_drivers.compute import COMPUTE, ComputerConfig
    from robot_drivers.ideal import GenericComputeDriver
    computer = GenericComputeDriver("bam-desktop")
    state = computer.read()                     # ComputerState: name, board, uptime, load_average, clock, filesystems
    state.load_average                          # the 1, 5 and 15 min averages
    computer.configure(ComputerConfig(sample_period=0.5))

WHY a contract for the computer (robotparts PEP 0010 §5: "compute | none yet | as adapter (a load/temperature telemetry
contract)"): a robot's computer is one of its parts, its heat and load matter to a run, and RobotDx already reads it.

WHY the computer's insides are NOT in this state (Zach, 2026-12-10: "the computer is a part just like any of the other
parts. and really the computer also has its sub parts, RAM, GPU, etc each of these are actually their own Part. with their
own page and everything"): a GPU is a part as a servo is, with its own contract (`GPU`), page and driver address
(robot_msgs `Pci`). Which GPU sits in which computer is RobotDx's connection tree (what is plugged into what: a PCIe slot, a
fan header, an NVMe slot), discovered, never encoded in a contract or a page. This state keeps only what no single sub-part
owns: the host name and board, how long it has been up, the kernel's load average (runnable tasks over every processor),
the system clock's sync and the filesystems (the operating system's, which may span drives: a ZFS pool over four disks).

Read-only: no `command()` and no physics. Its settings are the reader's own (how long loads and rates are averaged over);
nothing here changes the computer. `reboot` restarts the reader, never the computer. No `identify`: a computer has no
harmless way to show itself (RobotDx's rule, as an encoder).

WHY robot_msgs `Msg` types: a like_keras component's ports need a wire layout (robotparts PEP 0010 §6,
`component.wire`), and like_keras' codec lays out any robot_msgs `Msg` made of numbers, strings, arrays, tuples and nested
messages. robot_msgs has no computer message yet; these are proposed for it (docs/peps/0007-page-described-as-data.md).

Units are SI with robot_msgs' conventions: bytes (B), bytes/s, bits/s for links, Hz, W, s, degC (as ServoState), % for
load and duty (as psutil, NVML and hwmon report them), rpm for fan speed (as hwmon). A field a reader cannot read on this
host is None, never a made-up 0.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np
from robot_msgs import Msg
from robot_msgs._core import alias_name
from robot_msgs.std import Header

from robot_models.interfaces.core import Part, UtilityResult, finite_or_none
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, utilities_of, utility
from robot_drivers.pages import COMPUTE_PAGE

Array = np.ndarray


# ---------------------------------------------------------------------------------------------------- field rules
# Shared with interfaces.computer_parts: every message of the computer and its parts checks its fields the same way.


def _set(msg: object, name: str, value: object) -> None:
    object.__setattr__(msg, name, value)


def _array(owner: str, name: str, value: object, *, optional: bool = False) -> np.ndarray | None:
    if value is None:
        if optional:
            return None
        raise ValueError(f"{owner}.{name} is required")
    array = np.array(value, dtype=float, copy=True)
    if array.ndim != 1:
        raise ValueError(f"{owner}.{name} must be 1-D, got shape {array.shape}")
    array.setflags(write=False)
    return array


def _number(owner: str, name: str, value: object) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool):
        raise TypeError(f"{owner}.{name} is a number, got a bool")
    number = float(value)  # type: ignore[arg-type]
    if math.isnan(number):
        raise ValueError(f"{owner}.{name} is NaN: write None when it is not measured")
    return number


def _numbers(msg: object, names: tuple[str, ...]) -> None:
    for name in names:
        _set(msg, name, _number(type(msg).__name__, name, getattr(msg, name)))


def _texts(msg: object, name: str) -> None:
    items = tuple(getattr(msg, name))
    wrong = [type(item).__name__ for item in items if not isinstance(item, str)]
    if wrong:
        raise TypeError(f"{type(msg).__name__}.{name} holds names (str) only, got {wrong}")
    repeated = sorted({item for item in items if items.count(item) > 1})
    if repeated:
        raise ValueError(f"{type(msg).__name__}.{name}: names repeat: {repeated}")
    _set(msg, name, items)


# ---------------------------------------------------------------------------------------------------- the messages


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ClockState(Msg):
    """The system clock's sync. `source`: ``"chrony"``, ``"timedatectl"`` or ``""`` (none read); `synced`; `offset`: s,
    the clock minus the reference (chrony's "System time"); `server` it follows. Each None when the source does not say."""

    source: str = ""
    synced: bool | None = None
    offset: float | None = None
    server: str | None = None

    def __post_init__(self) -> None:
        _numbers(self, ("offset",))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ComputerState(Msg):
    """One sample of the machine itself, taken at `header.stamp` (s).

    - `name`: the host name; `board`: its maker and model as the firmware names them (DMI ``"Gigabyte B650 AORUS ELITE
      AX"``), ``""`` when not read.
    - `uptime`: s since boot.
    - `load_average`: the kernel's 1, 5 and 15 min load averages (runnable tasks over every processor, a count).
    - `clock`: the system clock's sync.
    - `filesystems`: every mounted filesystem the reader counts (one per device, as RobotDx's HD Usage), by mount point;
      `filesystem_total`, `filesystem_used`, `filesystem_free` (B) in the same order. WHY here and not on a drive: a
      filesystem is the operating system's, and one may span drives (the ZFS pool on /archive); a drive's page lists the
      mount points on its own partitions (`DiskState.mountpoints`).
    """

    name: str
    board: str = ""
    uptime: float
    load_average: Array
    clock: ClockState = field(default_factory=ClockState)
    filesystems: tuple[str, ...] = ()
    filesystem_total: Array = field(default_factory=lambda: np.zeros(0))
    filesystem_used: Array = field(default_factory=lambda: np.zeros(0))
    filesystem_free: Array = field(default_factory=lambda: np.zeros(0))
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _numbers(self, ("uptime",))
        _set(self, "load_average", _array("ComputerState", "load_average", self.load_average))
        if len(self.load_average) != 3:
            raise ValueError(f"ComputerState.load_average is the 1, 5 and 15 min averages, got {len(self.load_average)} values")
        for name, kind in (("clock", ClockState), ("header", Header)):
            if not isinstance(getattr(self, name), kind):
                raise TypeError(f"ComputerState.{name} must be a {kind.__name__}, got {type(getattr(self, name)).__name__}")
        _texts(self, "filesystems")
        for name in ("filesystem_total", "filesystem_used", "filesystem_free"):
            _set(self, name, _array("ComputerState", name, getattr(self, name)))
            if len(getattr(self, name)) != len(self.filesystems):
                raise ValueError(f"ComputerState.{name}: {len(getattr(self, name))} values for {len(self.filesystems)} filesystems")


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ReaderConfig(Msg):
    """The reader's settings, the same fields for the computer and each of its parts (each contract has its own subclass:
    `ComputerConfig`, `GpuConfig`, ...); nothing here changes the hardware. `None` is "not supported" (a read) or "leave
    as is" (a configure).

    WHY a subclass per contract and not this one type for all seven: a part's contract is told from its settings type
    (like_keras `contract_of`, `PartBase.configure`'s type check), as for every other part type.

    - `sample_period`: s, the window loads and rates are averaged over (psutil's interval), and the oldest a shared sample
      may be when this part reads it.
    """

    sample_period: float | None = None
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _set(self, "sample_period", finite_or_none("ReaderConfig", "sample_period", self.sample_period, positive=True))


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class ComputerConfig(ReaderConfig):
    """COMPUTE's settings: the reader's (`ReaderConfig`)."""


@runtime_checkable
class ReaderUtilities(Part, Protocol):
    """The two utilities every read-only computer part shares (the computer and its CPU, memory, GPU, ...): the
    reader's, never the hardware's. Not a driver type of its own; each part type's protocol extends it."""

    @utility(title="Check communication", effect="query", summary="read the part once and report how fast it answered")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart the reader: its settings return to the stored ones (the hardware is not restarted)")
    def reboot(self) -> UtilityResult: ...


@driver_type("compute", page=COMPUTE_PAGE)
@runtime_checkable
class ComputeDriver(ReaderUtilities, Protocol):
    """Anything that reads a host computer's own state (`ComputerState`), read-only."""

    def read(self) -> ComputerState: ...

    def settings(self) -> ComputerConfig: ...

    def configure(self, changes: ComputerConfig) -> ComputerConfig: ...


UTILITIES = utilities_of(ReaderUtilities)
CHECK_COMMS, REBOOT = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

COMPUTE = ComputeDriver.__contract__

# WHY wire aliases (robot_msgs 0.37): recordings carry the old registry names ("robot_drivers.compute/ComputerSettings");
# they still decode to the renamed class. That is data on disk: keep these even once the Python aliases go.
alias_name(f"{__name__}/ReaderSettings", ReaderConfig.type_name)
alias_name(f"{__name__}/ComputerSettings", ComputerConfig.type_name)

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"ComputerSettings": ("ComputerConfig", "robot_msgs 0.37: Settings -> Config"), "ReaderSettings": ("ReaderConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "Computer": "ComputeDriver"}, globals())

__all__ = ["COMPUTE", "ClockState", "ComputeDriver", "ComputerConfig", "ComputerState", "ReaderConfig",
           "ReaderUtilities", "UTILITIES"]
