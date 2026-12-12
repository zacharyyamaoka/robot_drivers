"""The encoder's outside: a shaft angle out (`JointState`, rad), settings in, no command.

    from robot_drivers import EncoderConfig, GenericEncoderDriver
    encoder = GenericEncoderDriver("shaft")
    encoder.read()                                       # JointState named ("shaft",)
    encoder.configure(EncoderConfig(zero_offset=0.1))  # the reading is the shaft angle minus zero_offset

WHY no identify (RobotDx's rule, io-diagnostics docs/actions-vocabulary-v0.1.md): "A driver whose device has no harmless
way to show itself does not register identify." An encoder has no light and nothing it can move. A simulated encoder
advances one `period_s` per `read()`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from robot_msgs.sensor import JointState

from robot_models.interfaces.core import Part, UtilityResult, finite_or_none
from robot_drivers._renames import renamed
from robot_drivers.driver_type import driver_type, utilities_of, utility


@dataclass(frozen=True, kw_only=True)
class EncoderConfig:
    """- `zero_offset`: rad, subtracted from the shaft angle (the reading is angle - zero_offset).
    - `filter_bandwidth`: Hz, the low-pass on the velocity it reports."""

    zero_offset: float | None = None
    filter_bandwidth: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "zero_offset", finite_or_none("EncoderConfig", "zero_offset", self.zero_offset))
        object.__setattr__(self, "filter_bandwidth",
                           finite_or_none("EncoderConfig", "filter_bandwidth", self.filter_bandwidth, positive=True))


@driver_type("encoder")
@runtime_checkable
class EncoderDriver(Part, Protocol):
    """Anything that reads a shaft angle (`JointState`, rad); settings in, no command, no identify."""

    def read(self) -> JointState: ...

    def settings(self) -> EncoderConfig: ...

    def configure(self, changes: EncoderConfig) -> EncoderConfig: ...

    @utility(title="Check communication", effect="query", summary="read the angle once and report how fast it answered")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts", summary="restart it: live settings return to the stored ones")
    def reboot(self) -> UtilityResult: ...


UTILITIES = utilities_of(EncoderDriver)
CHECK_COMMS, REBOOT = UTILITIES
RESET = REBOOT  # its name before the rename to reboot (docs/peps/0008)

ENCODER = EncoderDriver.__contract__

# WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): the old *Settings names import, warning.
_SETTINGS_TO_CONFIG = {"EncoderSettings": ("EncoderConfig", "robot_msgs 0.37: Settings -> Config")}
__getattr__ = renamed(__name__, {**_SETTINGS_TO_CONFIG, "Encoder": "EncoderDriver"}, globals())

__all__ = ["ENCODER", "EncoderDriver", "EncoderConfig", "UTILITIES"]
