"""The conveyor's outside: a belt speed in (robot_msgs `ServoCommand`, m/s), its travel and speed out (`JointState`, m).

    import math
    import numpy as np
    from robot_drivers import GenericConveyorDriver
    from robot_msgs.control import ServoCommand
    belt = GenericConveyorDriver("belt")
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

from robot_models.interfaces.core import Part, UtilityResult, finite_or_none
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, utilities_of, utility


@dataclass(frozen=True, kw_only=True)
class ConveyorSettings:
    """- `max_speed`: m/s, the belt never runs faster whatever a command asks.
    - `acceleration`: m/s^2, how fast the belt changes speed."""

    max_speed: float | None = None
    acceleration: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_speed", "acceleration"):
            object.__setattr__(self, name, finite_or_none("ConveyorSettings", name, getattr(self, name), positive=True))


@driver_type("conveyor")
@runtime_checkable
class ConveyorDriver(Part, Protocol):
    """Anything that drives a belt: a speed in (`ServoCommand`, m/s), its travel and speed out (`JointState`, m)."""

    def read(self) -> JointState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ConveyorSettings: ...

    def configure(self, changes: ConveyorSettings) -> ConveyorSettings: ...

    @utility(title="Check communication", effect="query", summary="read the belt once and report how fast it answered")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart the drive: the belt stops, live settings return to the stored ones")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (jog)", effect="moves", summary="run the belt slowly forward for one second, then stop")
    def identify(self) -> UtilityResult: ...


UTILITIES = utilities_of(ConveyorDriver)
CHECK_COMMS, REBOOT, IDENTIFY = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

CONVEYOR = ConveyorDriver.__contract__

__getattr__ = renamed(__name__, {"Conveyor": "ConveyorDriver"}, globals())

__all__ = ["CONVEYOR", "ConveyorDriver", "ConveyorSettings", "UTILITIES"]
