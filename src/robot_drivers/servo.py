"""The servo's outside: one joint, `ServoCommand` in, `ServoState` out, on any maker and any backend.

    from robot_drivers import IdealServo, ServoSettings
    servo = IdealServo("hinge")
    servo.read()                                   # ServoState named ("hinge",)
    servo.configure(ServoSettings(max_effort=2.0)) # ServoSettings read back
    servo.run("identify")                          # Identify (wiggle): +-5 deg, three cycles, back where it started

A servo is one joint (an arm is a tree of servos: P1, not this contract). Its `read()` names exactly `(servo.name,)`;
`command()` takes a robot_msgs `ServoCommand` naming exactly that joint (anything else is refused with ValueError,
nothing sent). A simulated servo advances one `period_s` per `command()`, never on `read()`.
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

# WHY ServoSettings is robot_msgs' message, re-exported here (2026-12-09, robotparts PEP 0010 §6 `component.wire`): a
# plain robot_models dataclass has no wire layout, so like_keras' DataRecorder skipped every servo's `settings` /
# `configure`. Same fields, units and checks as the dataclass that lived here; CameraSettings already works this way.
from robot_msgs.control import ServoCommand, ServoSettings, ServoState

from robot_models.interfaces.core import Contract, Part, Utility
from robot_drivers.pages import SERVO_PAGE


@runtime_checkable
class Servo(Part, Protocol):
    def read(self) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoSettings: ...

    def configure(self, changes: ServoSettings) -> ServoSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read it once and report the joint that answered and how fast",
                      "query")
RESET = Utility("reset", "Reset…", "restart it: live settings return to the stored ones, the joint stops", "interrupts")
IDENTIFY = Utility("identify", "Identify (wiggle)", "a slow +-5 deg wiggle about where it is, three cycles at ~1 Hz, then "
                   "hold where it started", "moves")
UTILITIES = (CHECK_COMMS, RESET, IDENTIFY)

SERVO = Contract("servo", Servo, ServoSettings, ServoState, ServoCommand, ("check_comms", "reset", "identify"),
                 page=SERVO_PAGE)

__all__ = ["SERVO", "Servo", "ServoSettings", "UTILITIES"]
