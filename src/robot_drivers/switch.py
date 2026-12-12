"""The switch's outside, one for every relay-switched load: on or off, read back, with a dead-man watchdog.

    from robot_drivers import GenericSwitchDriver
    from robot_msgs.control import SwitchCommand, SwitchConfig
    lamps = GenericSwitchDriver("lamps", "light")        # kind "light" (vacuum, air_valve later): the same calls
    lamps.command(SwitchCommand(name=("lamps",), on=True))
    lamps.read()                                         # SwitchState named ("lamps",): on, as the device reads it back
    lamps.configure(SwitchConfig(watchdog_timeout=10.0))   # s; off after 10 s without a command (0 = latched)
    lamps.run("identify")                                # Identify (flash): flip it for one second, then put it back

WHY one outside with kinds (docs/peps/0003-switch-outside-on-off-with-kinds.md), as the cameras are one outside with
kinds: a light, a vacuum and an air valve on the same relay boards differ only in what the relay switches, so a page,
a component and the conformance rules are written once. Zach, 2026-12-03, on the relay: "the object here is a hardware
relay. so its very simple interface just supports on and off".

The three messages are robot_msgs' (0.35: `SwitchCommand`, `SwitchState`, `SwitchConfig`), re-exported here as
ServoConfig is from servo.py, so like_keras records and transports every port and a driver's D1 codec converts them.
A twin runs on robot_models' standard switch model (`signatures.SteppedSwitch`, inner contract SWITCH_MODEL).
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

# WHY robot_msgs' messages, re-exported (PEP 0003): a settings dataclass with no wire layout is skipped by like_keras'
# DataRecorder; the servo's and camera's settings already work this way.
from robot_msgs.control import SwitchCommand, SwitchConfig, SwitchState

from robot_models.interfaces.core import Part, UtilityResult
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, utilities_of, utility
from robot_drivers.pages import SWITCH_PAGE

SWITCH_KINDS: tuple[str, ...] = ("light",)
"""What a switch switches. Every kind takes the same messages; `vacuum` and `air_valve` are added here when a driver
switches one."""


# WHY the light kind on this protocol: today every switch is a light; a vacuum or air valve takes the same messages, so
# it becomes a second decorated protocol (or this one's kind list) when a driver switches one (PEP 0003).
@driver_type("switch", page=SWITCH_PAGE, kind="light")
@runtime_checkable
class SwitchDriver(Part, Protocol):
    """Anything that switches a relay-switched load on or off and reads it back."""

    kind: str  # "light"

    def read(self) -> SwitchState: ...

    def command(self, command: SwitchCommand) -> None: ...

    def settings(self) -> SwitchConfig: ...

    def configure(self, changes: SwitchConfig) -> SwitchConfig: ...

    @utility(title="Check communication", effect="query", summary="ask the device whether it is on")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="changes", summary="switch it off and return the settings to the stored ones")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (flash)", effect="changes", summary="flip it for one second, then put it back as it was")
    def identify(self) -> UtilityResult: ...


UTILITIES = utilities_of(SwitchDriver)
CHECK_COMMS, REBOOT, IDENTIFY = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

SWITCH_LIGHT = SwitchDriver.__contract__

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"SwitchSettings": ("SwitchConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "Switch": "SwitchDriver"}, globals())

__all__ = ["SWITCH_KINDS", "SWITCH_LIGHT", "SwitchCommand", "SwitchDriver", "SwitchConfig", "SwitchState", "UTILITIES"]
