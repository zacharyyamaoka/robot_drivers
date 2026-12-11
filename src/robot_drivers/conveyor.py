"""The conveyor's outside: a belt speed in (robot_msgs `ServoCommand`, m/s), its travel and speed out (`JointState`, m).

    import math
    import numpy as np
    from robot_drivers import IdealConveyor
    from robot_msgs.control import ServoCommand
    belt = IdealConveyor("belt")
    belt.command(ServoCommand(name=("belt",), position=np.array([math.nan]), velocity=np.array([0.1])))
    belt.read()                         # JointState named ("belt",): position = travel (m), velocity = speed (m/s)

WHY a ServoCommand: robot_msgs has no belt command, and ServoCommand already takes "rad or m" and a NaN position
("no position target", moteus velocity mode). `mode=("stop",)` stops the belt. A simulated belt advances one `period_s`
per `command()`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from robot_msgs.control import ServoCommand
from robot_msgs.sensor import JointState

from robot_models.interfaces.core import Contract, Part, Utility, finite_or_none


@dataclass(frozen=True, kw_only=True)
class ConveyorSettings:
    """- `max_speed`: m/s, the belt never runs faster whatever a command asks.
    - `acceleration`: m/s^2, how fast the belt changes speed."""

    max_speed: float | None = None
    acceleration: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_speed", "acceleration"):
            object.__setattr__(self, name, finite_or_none("ConveyorSettings", name, getattr(self, name), positive=True))


@runtime_checkable
class Conveyor(Part, Protocol):
    def read(self) -> JointState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ConveyorSettings: ...

    def configure(self, changes: ConveyorSettings) -> ConveyorSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read the belt once and report how fast it answered", "query")
RESET = Utility("reset", "Reset…", "restart the drive: the belt stops, live settings return to the stored ones",
                "interrupts")
IDENTIFY = Utility("identify", "Identify (jog)", "run the belt slowly forward for one second, then stop", "moves")
UTILITIES = (CHECK_COMMS, RESET, IDENTIFY)

CONVEYOR = Contract("conveyor", Conveyor, ConveyorSettings, JointState, ServoCommand, ("check_comms", "reset", "identify"))

__all__ = ["CONVEYOR", "Conveyor", "ConveyorSettings", "UTILITIES"]
