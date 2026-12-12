"""The CAN bus's outside: a CAN / CAN-FD adapter's bus (an mjbots fdcanusb, a pi3hat bus) read like every other part.

    from robot_drivers.can_bus import GenericCanBusDriver
    from robot_msgs.control import CanBusConfig
    bus = GenericCanBusDriver("can0")
    status = bus.read()                                  # CanBusStatus: state, frame/error counts, bitrates, adapter
    status.state                                         # "active" / "warning" / "passive" / "bus_off"
    bus.configure(CanBusConfig(nominal_bitrate=5e5))   # the settings as they read back
    bus.reboot()                                         # UtilityResult: the controller restarts, back to active

Sensor-like: `read()` returns robot_msgs `CanBusStatus`, `settings()` robot_msgs `CanBusConfig`, and there is no
`command()`. Frames on the bus are the servos' business (each servo part owns its own traffic); this part reports the
bus they share.

WHY a part of its own (Pendulum Milestone 1, 2026-12-10): the fdcanusb is the link every moteus board hangs off, and
RobotDx already reads its `can status` (driver_moteus.diagnostics); as a contract it is read through the like_keras
component interface (`part_component`) like a servo or a camera, and a bus going passive shows up on its own page instead
of as servos that stopped answering.

WHY identify is a query here (RobotDx's rule, io-diagnostics docs/actions-vocabulary-v0.1.md: identify must be
harmless): an adapter has no light or motion a driver can trigger without putting frames on a bus other parts share, so
it shows itself by naming its address (serial number, USB port), the way a person tells one fdcanusb from another.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any, Protocol, runtime_checkable

import numpy as np

# WHY robot_msgs' messages, re-exported here (as ServoConfig): like_keras records and transports only robot_msgs
# messages, so the part, the component and the recording carry one dataclass.
from robot_msgs.control import (
    CAN_BUS_STATES,
    CanBusConfig,
    CanBusStatus,
    DeviceAddress,
    ServoCommand,
    address_key,
)
from robot_msgs.std import Header

from robot_models.interfaces.base import PartBase
from robot_models.interfaces.core import Part, UtilityResult
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, optional_utilities_of, utilities_of, utility
from robot_drivers.pages import CAN_BUS_PAGE
from robot_drivers.utilities import Console, StandardUtilities

# ISO 11898-1 fault confinement thresholds on the transmit / receive error counters (TEC / REC).
WARNING_COUNT = 96
PASSIVE_COUNT = 128
BUS_OFF_COUNT = 256


def bus_state(tx_error_count: int, rx_error_count: int) -> str:
    """The fault-confinement state the error counters put a controller in: bus_off once TEC passes 255, passive once
    either passes 127, warning from 96, else active."""
    if tx_error_count >= BUS_OFF_COUNT:
        return "bus_off"
    if tx_error_count >= PASSIVE_COUNT or rx_error_count >= PASSIVE_COUNT:
        return "passive"
    if tx_error_count >= WARNING_COUNT or rx_error_count >= WARNING_COUNT:
        return "warning"
    return "active"


@driver_type("can_bus", page=CAN_BUS_PAGE)
@runtime_checkable
class CanBusDriver(Part, Protocol):
    """Anything that reports a CAN / CAN-FD adapter's bus: `CanBusStatus` out, `CanBusConfig`, no command."""

    def read(self) -> CanBusStatus: ...

    def settings(self) -> CanBusConfig: ...

    def configure(self, changes: CanBusConfig) -> CanBusConfig: ...

    @utility(title="Check communication", effect="query",
             summary="ask the adapter for its bus status once and report how fast it answered")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart the adapter's CAN controller: bus settings return to the stored ones, the error counters "
                     "clear and a bus-off controller rejoins the bus; frames in flight are lost")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (address)", effect="query",
             summary="report which adapter this is (its device address: serial number, USB port) without sending "
                     "anything on the bus")
    def identify(self) -> UtilityResult: ...

    # optional: the bus-level utilities (docs/research/driver-utilities-2026-12-11.md §b, §2: the bus owns the transport)
    @utility(title="Find devices (scan CAN IDs)", effect="query", optional=True,
             summary="list every id that answers on this bus, against the ids expected there")
    def scan_ids(self) -> UtilityResult: ...

    @utility(title="Stop all", effect="interrupts", optional=True,
             summary="stop every motor on this bus now (each takes its stop mode: no effort)")
    def stop_all(self) -> UtilityResult: ...


UTILITIES = utilities_of(CanBusDriver)
OPTIONAL_UTILITIES = optional_utilities_of(CanBusDriver, common=False)
SCAN_IDS, STOP_ALL = OPTIONAL_UTILITIES
CHECK_COMMS, REBOOT, IDENTIFY = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

CAN_BUS = CanBusDriver.__contract__

# ---------------------------------------------------------------------------------------------------- the M0 bus
# WHY here and not in ideal.py: the M0 lives beside its contract, so the contract lands as one self-contained module.


class GenericCanBusDriver(StandardUtilities, PartBase):
    """A made-up CAN-FD bus at 1 Mbit/s arbitration and 5 Mbit/s data, `frame_rate_hz` frames each way. Each `read()`
    advances one `period_s`: the frame counts grow, the transmit error counter grows by `tx_errors_per_read` (0: a
    healthy bus), and the state follows the counters (`bus_state`). `reboot` restarts the controller: stored
    settings, counters cleared, back to active. Refuses an arbitration bitrate above 1 Mbit/s (ISO 11898-1's ceiling)
    and a data bitrate slower than arbitration.

    Its optional utilities: `scan_ids` (the `devices` that answer their `check_comms`, by CAN id, against
    `expected_ids`), `stop_all` (each device takes a stop command: no effort), `startup` (check_comms, scan_ids) and,
    with a `console`, `open_console` (`{ids}`: the answering ids, comma-joined; `{port}`: the adapter's address key)."""

    settings_type = CanBusConfig
    UTILITIES = UTILITIES + OPTIONAL_UTILITIES
    STARTUP_STEPS = ("check_comms", "scan_ids")

    def __init__(self, name: str = "can0", *, adapter: DeviceAddress | None = None, frame_rate_hz: float = 1000.0,
                 period_s: float = 0.01, tx_errors_per_read: int = 0, nominal_bitrate: float = 1e6,
                 data_bitrate: float = 5e6, fd: bool = True, termination: bool = True,
                 devices: Mapping[int, Any] | None = None, expected_ids: tuple[int, ...] = (),
                 console: Console | None = None) -> None:
        super().__init__(name)
        self.devices = dict(devices or {})
        self.expected_ids = tuple(int(each) for each in expected_ids)
        self.console = console
        self.adapter, self.frame_rate_hz, self.period_s = adapter, float(frame_rate_hz), float(period_s)
        self.tx_errors_per_read = int(tx_errors_per_read)
        self._stored = {"nominal_bitrate": float(nominal_bitrate), "data_bitrate": float(data_bitrate), "fd": bool(fd),
                        "termination": bool(termination)}
        self._t = 0.0
        self._restart()

    def _restart(self) -> None:
        self._live = dict(self._stored)
        self._tx_frames = self._rx_frames = self._tx_errors = 0

    def _read(self) -> CanBusStatus:
        self._t += self.period_s
        state = bus_state(self._tx_errors, 0)
        frames = 0 if state == "bus_off" else round(self.frame_rate_hz * self.period_s)
        self._tx_frames += frames
        self._rx_frames += frames
        status = CanBusStatus(state=state, tx_frame_count=self._tx_frames, rx_frame_count=self._rx_frames,
                              tx_error_count=self._tx_errors, rx_error_count=0,
                              nominal_bitrate=self._live["nominal_bitrate"],
                              data_bitrate=self._live["data_bitrate"] if self._live["fd"] else None,
                              adapter=self.adapter, header=Header(stamp=self._t, frame_id=self.name))
        self._tx_errors += self.tx_errors_per_read  # WHY after: the first read sees a clean bus
        return status

    def _settings(self) -> CanBusConfig:
        return CanBusConfig(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        wanted = {**self._live, **changes}
        if wanted["nominal_bitrate"] > 1e6:
            raise ValueError(f"{self.name!r}: nominal_bitrate {wanted['nominal_bitrate']} bit/s is above CAN's 1 Mbit/s "
                             "arbitration ceiling")
        if wanted["data_bitrate"] < wanted["nominal_bitrate"]:
            raise ValueError(f"{self.name!r}: data_bitrate {wanted['data_bitrate']} bit/s is slower than nominal_bitrate "
                             f"{wanted['nominal_bitrate']} bit/s")
        self._live = wanted

    def _reset(self) -> None:
        self._restart()

    def _identify(self) -> dict[str, Any]:
        return {"adapter": address_key(self.adapter) if self.adapter is not None else "", "name": self.name}

    # ---- the bus's optional utilities (CanBusDriver.scan_ids / stop_all)
    def scan_ids(self) -> UtilityResult:
        return self.run("scan_ids")

    def stop_all(self) -> UtilityResult:
        return self.run("stop_all")

    def _answering(self) -> list[int]:
        return sorted(can_id for can_id, device in self.devices.items() if device.run("check_comms").ok)

    def _scan_ids(self) -> dict[str, Any]:
        ids = self._answering()
        missing = [each for each in self.expected_ids if each not in ids]
        unexpected = [each for each in ids if self.expected_ids and each not in self.expected_ids]
        return {"ids": _joined(ids), "count": len(ids), "missing": _joined(missing), "unexpected": _joined(unexpected)}

    def _stop_all(self) -> dict[str, Any]:
        for device in self.devices.values():
            device.command(ServoCommand(name=(device.name,), position=np.array([np.nan]), mode=("stop",)))
        return {"stopped": len(self.devices)}

    def console_fields(self) -> dict[str, Any]:
        return {"name": self.name, "ids": _joined(self._answering()),
                "port": address_key(self.adapter) if self.adapter is not None else ""}


def _joined(ids: list[int]) -> str:
    return ",".join(str(each) for each in ids)


# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"CanBusSettings": ("CanBusConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "CanBus": "CanBusDriver", "IdealCanBus": "GenericCanBusDriver"}, globals())

__all__ = [
    "BUS_OFF_COUNT", "CAN_BUS", "CAN_BUS_STATES", "CanBusDriver", "CanBusConfig", "CanBusStatus", "GenericCanBusDriver",
    "PASSIVE_COUNT", "UTILITIES", "WARNING_COUNT", "bus_state",
]
