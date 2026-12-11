"""The switch's outside, one for every relay-switched load: on or off, read back, with a dead-man watchdog.

    from robot_drivers import IdealSwitch
    from robot_msgs.control import SwitchCommand, SwitchSettings
    lamps = IdealSwitch("lamps", "light")                # kind "light" (vacuum, air_valve later): the same calls
    lamps.command(SwitchCommand(name=("lamps",), on=True))
    lamps.read()                                         # SwitchState named ("lamps",): on, as the device reads it back
    lamps.configure(SwitchSettings(watchdog_timeout=10.0))   # s; off after 10 s without a command (0 = latched)
    lamps.run("identify")                                # Identify (flash): flip it for one second, then put it back

WHY one outside with kinds (docs/peps/0003-switch-outside-on-off-with-kinds.md), as the cameras are one outside with
kinds: a light, a vacuum and an air valve on the same relay boards differ only in what the relay switches, so a page,
a component and the conformance rules are written once. Zach, 2026-12-03, on the relay: "the object here is a hardware
relay. so its very simple interface just supports on and off".

The three messages are robot_msgs' (0.35: `SwitchCommand`, `SwitchState`, `SwitchSettings`), re-exported here as
ServoSettings is from servo.py, so like_keras records and transports every port and a driver's D1 codec converts them.
A twin runs on robot_models' standard switch model (`signatures.SteppedSwitch`, inner contract SWITCH_MODEL).
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

# WHY robot_msgs' messages, re-exported (PEP 0003): a settings dataclass with no wire layout is skipped by like_keras'
# DataRecorder; the servo's and camera's settings already work this way.
from robot_msgs.control import SwitchCommand, SwitchSettings, SwitchState

from robot_models.interfaces.core import Contract, Part, Utility
from robot_drivers.pages import SWITCH_PAGE

SWITCH_KINDS: tuple[str, ...] = ("light",)
"""What a switch switches. Every kind takes the same messages; `vacuum` and `air_valve` are added here when a driver
switches one."""


@runtime_checkable
class Switch(Part, Protocol):
    kind: str  # "light"

    def read(self) -> SwitchState: ...

    def command(self, command: SwitchCommand) -> None: ...

    def settings(self) -> SwitchSettings: ...

    def configure(self, changes: SwitchSettings) -> SwitchSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "ask the device whether it is on", "query")
RESET = Utility("reset", "Reset…", "switch it off and return the settings to the stored ones", "changes")
IDENTIFY = Utility("identify", "Identify (flash)", "flip it for one second, then put it back as it was", "changes")
UTILITIES = (CHECK_COMMS, RESET, IDENTIFY)

SWITCH_LIGHT = Contract("switch", Switch, SwitchSettings, SwitchState, SwitchCommand, ("check_comms", "reset", "identify"),
                        kind="light", page=SWITCH_PAGE)

__all__ = ["SWITCH_KINDS", "SWITCH_LIGHT", "Switch", "SwitchCommand", "SwitchSettings", "SwitchState", "UTILITIES"]
