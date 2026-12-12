"""A computer's own parts, each a part type of its own: CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE, read-only.

    from robot_drivers.computer_parts import GPU
    from robot_drivers.ideal import GenericGpuDriver
    gpu = GenericGpuDriver("NVIDIA GeForce RTX 4080 SUPER")
    state = gpu.read()                          # GpuState: load, memory, temperature, power, fans, clocks
    state.temperature                           # degC
    GPU.page                                    # the page every GPU is drawn with

WHY a contract per part (Zach, 2026-12-10: "the computer is a part just like any of the other parts. and really the computer
also has its sub parts, RAM, GPU, etc each of these are actually their own Part. with their own page and everything"):
a GPU, a fan or a drive is a part as a servo is: one contract, one page for every part of its type, one driver address
(robot_msgs `Pci`, `Hwmon`, `Block`, ...), the same conformance suite. Before this they were tuples inside the computer's
state, drawn as sub-pages (`Children`), which made the computer a special case.

WHY no nesting here: which computer holds which GPU (a PCIe slot), which fan header a fan is on, which NVMe slot a drive
sits in, is RobotDx's connection tree, discovered; a contract or a page never encodes it. The machine's own readings (host
name, board, uptime, load average, clock, filesystems) are COMPUTE's (`interfaces.compute`).

Each part is read-only: no `command()`, no `identify`; utilities check_comms and reboot (the reader, never the hardware);
settings are the reader's own (`ReaderConfig`' one field, `sample_period`; a subclass per contract: `CpuConfig`, ...). Units as `interfaces.compute`: B, B/s, bit/s, Hz,
W, s, degC, %, rpm; a field a reader cannot read on this host is None, never a made-up 0.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np
from robot_msgs import Msg
from robot_msgs._core import alias_name
from robot_msgs.std import Header

from robot_drivers.compute import UTILITIES, ReaderConfig, ReaderUtilities, _array, _numbers, _set, _texts
from robot_models.interfaces.core import Contract, Part
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type
from robot_drivers.pages import (
    CPU_PAGE,
    DISK_PAGE,
    FAN_PAGE,
    GPU_PAGE,
    MEMORY_PAGE,
    NETWORK_INTERFACE_PAGE,
)

Array = np.ndarray


def _header(msg: object) -> None:
    if not isinstance(getattr(msg, "header"), Header):
        raise TypeError(f"{type(msg).__name__}.header must be a Header, got {type(getattr(msg, 'header')).__name__}")


# ---------------------------------------------------------------------------------------------------- the messages


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class CpuState(Msg):
    """One processor (a physical package).

    - `model`: as the OS names it (``"AMD Ryzen 9 7900X 12-Core Processor"``).
    - `load`: %, one per logical core, averaged over the settings' `sample_period`.
    - `frequency`: Hz, one per logical core (psutil `cpu_freq(percpu=True)`); None when not reported.
    - `temperature`: degC, the package (hwmon k10temp Tctl / coretemp Package); None when no sensor.
    - `logical_cores`, `physical_cores`: counts; physical None when not reported.

    The kernel's load average is the computer's (`ComputerState.load_average`): it counts tasks over every processor.
    """

    model: str = ""
    load: Array
    frequency: Array | None = None
    temperature: float | None = None
    logical_cores: int
    physical_cores: int | None = None
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _set(self, "load", _array("CpuState", "load", self.load))
        _set(self, "frequency", _array("CpuState", "frequency", self.frequency, optional=True))
        _numbers(self, ("temperature",))
        _header(self)
        if self.logical_cores != len(self.load):
            raise ValueError(f"CpuState: {self.logical_cores} logical cores but {len(self.load)} loads")
        if self.frequency is not None and len(self.frequency) != len(self.load):
            raise ValueError(f"CpuState: {len(self.frequency)} frequencies for {len(self.load)} cores")


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class MemoryState(Msg):
    """RAM and swap, in bytes. `used` is total - available (what programs hold; the page cache is not counted)."""

    total: int
    available: int
    used: int
    swap_total: int = 0
    swap_used: int = 0
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _header(self)
        for name in ("total", "available", "used", "swap_total", "swap_used"):
            if getattr(self, name) < 0:
                raise ValueError(f"MemoryState.{name} is a byte count, got {getattr(self, name)}")


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class GpuState(Msg):
    """One graphics card (NVML, else nvidia-smi).

    - `name` (``"NVIDIA GeForce RTX 4080 SUPER"``), `index` as the driver numbers it, `uuid`, `bus_id` (PCI, lower case).
    - `load`: %, the share of time a kernel ran.
    - `memory_used`, `memory_total`: B.
    - `temperature`: degC. `power`, `power_limit`: W.
    - `fan_duty`: %, one per fan of the card (NVML reports a duty, not a speed).
    - `clock`, `memory_clock`: Hz (the SM clock and the memory clock).
    """

    name: str
    index: int = 0
    uuid: str = ""
    bus_id: str = ""
    load: float | None = None
    memory_used: int | None = None
    memory_total: int | None = None
    temperature: float | None = None
    power: float | None = None
    power_limit: float | None = None
    fan_duty: Array | None = None
    clock: float | None = None
    memory_clock: float | None = None
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _numbers(self, ("load", "temperature", "power", "power_limit", "clock", "memory_clock"))
        _set(self, "fan_duty", _array("GpuState", "fan_duty", self.fan_duty, optional=True))
        _header(self)


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class FanState(Msg):
    """One fan the board reports (hwmon `fanN_input` / `pwmN`).

    - `name`: the fan as a person reads it (``"CPU fan"``, or the chip and channel ``"it8689 fan2"``).
    - `rpm`: its speed; `duty`: %, the drive it is given (pwm / 255); each None when not reported.
    - `alarm`: the chip's own alarm flag, None when it has none.
    """

    name: str
    rpm: float | None = None
    duty: float | None = None
    alarm: bool | None = None
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _numbers(self, ("rpm", "duty"))
        _header(self)


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class DiskState(Msg):
    """One drive (a whole block device, never a partition).

    - `name`: its kernel name (``"nvme0n1"``); `model` and `serial` as the drive reports them (sysfs), ``""`` when not read.
    - `capacity`: B, the drive's size; None when not read.
    - `temperature`: degC (hwmon nvme / drivetemp), None when not reported.
    - `read_rate`, `write_rate`: B/s over the last sample; None on the first read (a rate needs two).
    - `mountpoints`: the mount points of the filesystems on its partitions (their usage is the computer's
      `filesystems`: a filesystem may span drives).
    """

    name: str
    model: str = ""
    serial: str = ""
    capacity: int | None = None
    temperature: float | None = None
    read_rate: float | None = None
    write_rate: float | None = None
    mountpoints: tuple[str, ...] = ()
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _numbers(self, ("temperature", "read_rate", "write_rate"))
        _texts(self, "mountpoints")
        _header(self)


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class NetworkInterfaceState(Msg):
    """One network interface.

    - `name` (``"enp5s0"``), `up`.
    - `link_speed`: bit/s the card linked at, None when it reports none.
    - `receive_rate`, `send_rate`: B/s over the last sample; None on the first read.
    """

    name: str
    up: bool
    link_speed: float | None = None
    receive_rate: float | None = None
    send_rate: float | None = None
    header: Header = field(default_factory=Header)

    def __post_init__(self) -> None:
        _numbers(self, ("link_speed", "receive_rate", "send_rate"))
        _header(self)


# ---------------------------------------------------------------------------------------------------- the settings
# Each the reader's own (`ReaderConfig`: sample_period), one class per contract so a part's contract is told from its type.


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class CpuConfig(ReaderConfig):
    """CPU's settings: the reader's."""


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class MemoryConfig(ReaderConfig):
    """MEMORY's settings: the reader's."""


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class GpuConfig(ReaderConfig):
    """GPU's settings: the reader's."""


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class FanConfig(ReaderConfig):
    """FAN's settings: the reader's."""


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class DiskConfig(ReaderConfig):
    """DISK's settings: the reader's."""


@dataclass(frozen=True, eq=False, repr=False, kw_only=True)
class NetworkInterfaceConfig(ReaderConfig):
    """NETWORK_INTERFACE's settings: the reader's."""


# ---------------------------------------------------------------------------------------------------- the protocols


# WHY settings() and configure() typed on each (proposal B, 2026-12-11): the old CpuPart, ... declared only read(), so
# their settings type lived only in the hand-written Contract; typed here, the Contract is derived from the protocol.


@driver_type("cpu", page=CPU_PAGE)
@runtime_checkable
class CpuDriver(ReaderUtilities, Protocol):
    def read(self) -> CpuState: ...

    def settings(self) -> CpuConfig: ...

    def configure(self, changes: CpuConfig) -> CpuConfig: ...


@driver_type("memory", page=MEMORY_PAGE)
@runtime_checkable
class MemoryDriver(ReaderUtilities, Protocol):
    def read(self) -> MemoryState: ...

    def settings(self) -> MemoryConfig: ...

    def configure(self, changes: MemoryConfig) -> MemoryConfig: ...


@driver_type("gpu", page=GPU_PAGE)
@runtime_checkable
class GpuDriver(ReaderUtilities, Protocol):
    def read(self) -> GpuState: ...

    def settings(self) -> GpuConfig: ...

    def configure(self, changes: GpuConfig) -> GpuConfig: ...


@driver_type("fan", page=FAN_PAGE)
@runtime_checkable
class FanDriver(ReaderUtilities, Protocol):
    def read(self) -> FanState: ...

    def settings(self) -> FanConfig: ...

    def configure(self, changes: FanConfig) -> FanConfig: ...


@driver_type("disk", page=DISK_PAGE)
@runtime_checkable
class DiskDriver(ReaderUtilities, Protocol):
    def read(self) -> DiskState: ...

    def settings(self) -> DiskConfig: ...

    def configure(self, changes: DiskConfig) -> DiskConfig: ...


@driver_type("network_interface", page=NETWORK_INTERFACE_PAGE)
@runtime_checkable
class NetworkInterfaceDriver(ReaderUtilities, Protocol):
    def read(self) -> NetworkInterfaceState: ...

    def settings(self) -> NetworkInterfaceConfig: ...

    def configure(self, changes: NetworkInterfaceConfig) -> NetworkInterfaceConfig: ...


# ---------------------------------------------------------------------------------------------------- the contracts

CPU = CpuDriver.__contract__
MEMORY = MemoryDriver.__contract__
GPU = GpuDriver.__contract__
FAN = FanDriver.__contract__
DISK = DiskDriver.__contract__
NETWORK_INTERFACE = NetworkInterfaceDriver.__contract__

COMPUTER_PARTS: dict[str, Contract] = {c.key: c for c in (CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE)}
"""Every computer-part contract by key: ``cpu``, ``memory``, ``gpu``, ``fan``, ``disk``, ``network_interface``."""

# WHY wire aliases (robot_msgs 0.37): recordings carry the old registry names ("robot_drivers.compute/ComputerSettings");
# they still decode to the renamed class. That is data on disk: keep these even once the Python aliases go.
alias_name(f"{__name__}/CpuSettings", CpuConfig.type_name)
alias_name(f"{__name__}/MemorySettings", MemoryConfig.type_name)
alias_name(f"{__name__}/GpuSettings", GpuConfig.type_name)
alias_name(f"{__name__}/FanSettings", FanConfig.type_name)
alias_name(f"{__name__}/DiskSettings", DiskConfig.type_name)
alias_name(f"{__name__}/NetworkInterfaceSettings", NetworkInterfaceConfig.type_name)

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"CpuSettings": ("CpuConfig", "robot_msgs 0.37: Settings -> Config"), "MemorySettings": ("MemoryConfig", "robot_msgs 0.37: Settings -> Config"), "GpuSettings": ("GpuConfig", "robot_msgs 0.37: Settings -> Config"), "FanSettings": ("FanConfig", "robot_msgs 0.37: Settings -> Config"), "DiskSettings": ("DiskConfig", "robot_msgs 0.37: Settings -> Config"), "NetworkInterfaceSettings": ("NetworkInterfaceConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "CpuPart": "CpuDriver", "MemoryPart": "MemoryDriver", "GpuPart": "GpuDriver",
                                 "FanPart": "FanDriver", "DiskPart": "DiskDriver",
                                 "NetworkInterfacePart": "NetworkInterfaceDriver"}, globals())

__all__ = [
    "COMPUTER_PARTS", "CPU", "CpuDriver", "CpuConfig", "CpuState", "DISK", "DiskDriver", "DiskConfig", "DiskState",
    "FAN", "FanDriver", "FanConfig", "FanState", "GPU", "GpuDriver", "GpuConfig", "GpuState", "MEMORY",
    "MemoryDriver", "MemoryConfig", "MemoryState", "NETWORK_INTERFACE", "NetworkInterfaceDriver",
    "NetworkInterfaceConfig", "NetworkInterfaceState", "ReaderConfig", "UTILITIES",
]
