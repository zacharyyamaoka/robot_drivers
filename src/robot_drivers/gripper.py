"""The gripper's outside: robot_msgs `GripperCommand` (width m, max_effort N) in, a `JointState` of its width out.

    from robot_drivers import IdealGripper
    from robot_msgs.control import GripperCommand
    gripper = IdealGripper("claw")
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

from robot_models.interfaces.core import Contract, Part, Utility, finite_or_none


@dataclass(frozen=True, kw_only=True)
class GripperSettings:
    """- `max_effort`: N, the grip force cap the gripper never exceeds whatever a command asks.
    - `speed`: m/s, how fast the jaws open and close."""

    max_effort: float | None = None
    speed: float | None = None

    def __post_init__(self) -> None:
        for name in ("max_effort", "speed"):
            object.__setattr__(self, name, finite_or_none("GripperSettings", name, getattr(self, name), positive=True))


@runtime_checkable
class Gripper(Part, Protocol):
    def read(self) -> JointState: ...

    def command(self, command: GripperCommand) -> None: ...

    def settings(self) -> GripperSettings: ...

    def configure(self, changes: GripperSettings) -> GripperSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read its width once and report how fast it answered", "query")
RESET = Utility("reset", "Reset…", "restart it: live settings return to the stored ones, the jaws stop", "interrupts")
IDENTIFY = Utility("identify", "Identify (twitch)", "open the jaws a few millimetres and back", "moves")
UTILITIES = (CHECK_COMMS, RESET, IDENTIFY)

GRIPPER = Contract("gripper", Gripper, GripperSettings, JointState, GripperCommand, ("check_comms", "reset", "identify"))

__all__ = ["GRIPPER", "Gripper", "GripperSettings", "UTILITIES"]
