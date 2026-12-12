"""The gripper's outside: robot_msgs `GripperCommand` (width m, max_effort N) in, a `JointState` of its width out.

    from robot_drivers import GenericGripperDriver
    from robot_msgs.control import GripperCommand
    gripper = GenericGripperDriver("claw")
    gripper.command(GripperCommand(width=0.02, max_effort=10.0))
    gripper.read()                       # JointState named ("claw",): position = width (m), effort = grip force (N)

WHY a JointState and not a new GripperState: robot_msgs has no gripper state, and a jaw's width is one prismatic
coordinate (ROS grippers report a JointState too; like_keras's pick-place cell already does). A simulated gripper advances
one `period_s` per `command()`; repeating the same command holds it.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from robot_msgs.control import GripperCommand
from robot_msgs.sensor import JointState

from robot_models.interfaces.core import Part, UtilityResult, finite_or_none
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, utilities_of, utility


@dataclass(frozen=True, kw_only=True)
class GripperConfig:
    """- `max_effort`: N, the grip force cap the gripper never exceeds whatever a command asks.
    - `speed`: m/s, how fast the jaws open and close."""

    max_effort: float | None = None
    speed: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_effort", "speed"):
            object.__setattr__(self, name, finite_or_none("GripperConfig", name, getattr(self, name), positive=True))


@driver_type("gripper")
@runtime_checkable
class GripperDriver(Part, Protocol):
    """Anything that drives a gripper: `GripperCommand` in, a `JointState` of its width out."""

    def read(self) -> JointState: ...

    def command(self, command: GripperCommand) -> None: ...

    def settings(self) -> GripperConfig: ...

    def configure(self, changes: GripperConfig) -> GripperConfig: ...

    @utility(title="Check communication", effect="query", summary="read its width once and report how fast it answered")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart it: live settings return to the stored ones, the jaws stop")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (twitch)", effect="moves", summary="open the jaws a few millimetres and back")
    def identify(self) -> UtilityResult: ...


UTILITIES = utilities_of(GripperDriver)
CHECK_COMMS, REBOOT, IDENTIFY = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

GRIPPER = GripperDriver.__contract__

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"GripperSettings": ("GripperConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "Gripper": "GripperDriver"}, globals())

__all__ = ["GRIPPER", "GripperDriver", "GripperConfig", "UTILITIES"]
