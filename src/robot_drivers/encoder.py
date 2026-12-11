"""The encoder's outside: a shaft angle out (`JointState`, rad), settings in, no command.

    from robot_drivers import EncoderSettings, IdealEncoder
    encoder = IdealEncoder("shaft")
    encoder.read()                                       # JointState named ("shaft",)
    encoder.configure(EncoderSettings(zero_offset=0.1))  # the reading is the shaft angle minus zero_offset

WHY no identify (RobotDx's rule, io-diagnostics docs/actions-vocabulary-v0.1.md): "A driver whose device has no harmless
way to show itself does not register identify." An encoder has no light and nothing it can move. A simulated encoder
advances one `period_s` per `read()`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from robot_msgs.sensor import JointState

from robot_models.interfaces.core import Contract, Part, Utility, finite_or_none


@dataclass(frozen=True, kw_only=True)
class EncoderSettings:
    """- `zero_offset`: rad, subtracted from the shaft angle (the reading is angle - zero_offset).
    - `filter_bandwidth`: Hz, the low-pass on the velocity it reports."""

    zero_offset: float | None = None
    filter_bandwidth: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "zero_offset", finite_or_none("EncoderSettings", "zero_offset", self.zero_offset))
        object.__setattr__(self, "filter_bandwidth",
                           finite_or_none("EncoderSettings", "filter_bandwidth", self.filter_bandwidth, positive=True))


@runtime_checkable
class Encoder(Part, Protocol):
    def read(self) -> JointState: ...

    def settings(self) -> EncoderSettings: ...

    def configure(self, changes: EncoderSettings) -> EncoderSettings: ...


CHECK_COMMS = Utility("check_comms", "Check communication", "read the angle once and report how fast it answered", "query")
RESET = Utility("reset", "Reset…", "restart it: live settings return to the stored ones", "interrupts")
UTILITIES = (CHECK_COMMS, RESET)

ENCODER = Contract("encoder", Encoder, EncoderSettings, JointState, None, ("check_comms", "reset"))

__all__ = ["ENCODER", "Encoder", "EncoderSettings", "UTILITIES"]
