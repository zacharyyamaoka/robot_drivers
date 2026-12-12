"""The servo's outside: one joint, `ServoCommand` in, `ServoState` out, on any maker and any backend.

    from robot_drivers import GenericServoDriver, ServoConfig
    servo = GenericServoDriver("hinge")
    servo.read()                                   # ServoState named ("hinge",)
    servo.configure(ServoConfig(max_effort=2.0))   # ServoConfig read back
    servo.run("identify")                          # Identify (wiggle): +-5 deg, three cycles, back where it started

A servo is one joint (an arm is a tree of servos: P1, not this contract). Its `read()` names exactly `(servo.name,)`;
`command()` takes a robot_msgs `ServoCommand` naming exactly that joint (anything else is refused with ValueError,
nothing sent). A simulated servo advances one `period_s` per `command()`, never on `read()`.
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

# WHY ServoConfig is robot_msgs' message, re-exported here (2026-12-09, robotparts PEP 0010 §6 `component.wire`): a
# plain robot_models dataclass has no wire layout, so like_keras' DataRecorder skipped every servo's `settings` /
# `configure`. Same fields, units and checks as the dataclass that lived here; CameraConfig already works this way.
from robot_msgs.control import ServoCommand, ServoConfig, ServoState

from robot_models.interfaces.core import Part, UtilityResult
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, optional_utilities_of, utilities_of, utility
from robot_drivers.pages import SERVO_PAGE


# WHY the markers: the README shows this class verbatim (tests/test_docs_clickable_types.py keeps them equal).
# --8<-- [start:protocol]
@driver_type("servo", page=SERVO_PAGE)
@runtime_checkable
class ServoDriver(Part, Protocol):
    """Anything that drives one servo joint (the generic driver, a vendor's twin, the vendor's real board)."""

    def read(self) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoConfig: ...

    def configure(self, changes: ServoConfig) -> ServoConfig: ...

    @utility(title="Check communication", effect="query",
             summary="read it once and report the joint that answered and how fast")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart it: live settings return to the stored ones, the joint stops")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (wiggle)", effect="moves",
             summary="a slow +-5 deg wiggle about where it is, three cycles at ~1 Hz, then hold where it started")
    def identify(self) -> UtilityResult: ...

    # optional: a driver that offers one is checked on it; one that does not still is a ServoDriver
    @utility(title="Clear faults", effect="changes", optional=True,
             summary="acknowledge latched faults (a tripped watchdog) so the joint answers commands again; no motion")
    def clear_faults(self) -> UtilityResult: ...

    @utility(title="Set zero here…", effect="changes", optional=True,
             summary="where the joint is now reads as zero from here on; it does not move")
    def set_zero(self) -> UtilityResult: ...
# --8<-- [end:protocol]


UTILITIES = utilities_of(ServoDriver)
OPTIONAL_UTILITIES = optional_utilities_of(ServoDriver, common=False)
CLEAR_FAULTS, SET_ZERO = OPTIONAL_UTILITIES
CHECK_COMMS, REBOOT, IDENTIFY = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

SERVO = ServoDriver.__contract__
"""The servo's Contract, derived from `ServoDriver` (docs/peps/0008); kept for the code that reads a Contract."""

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"ServoSettings": ("ServoConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "Servo": "ServoDriver"}, globals())

__all__ = ["OPTIONAL_UTILITIES", "SERVO", "ServoDriver", "ServoConfig", "UTILITIES"]
