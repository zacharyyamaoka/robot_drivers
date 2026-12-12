"""`check(protocol, make)`: run a driver type's conformance suite on any driver, in one call.

    from robot_drivers import GenericServoDriver, ServoDriver, check
    report = check(ServoDriver, lambda: GenericServoDriver("hinge"))
    print(report)            # ServoDriver: 15 pass, 0 fail
    report.failed            # [(check name, why), ...]; [] when every check that applies passed

The protocol says which suite: its `__contract__` (`@driver_type`). `make` returns a fresh open driver each call (a check
may close it). Built on `robot_drivers.conformance.run_case`, the same rulers `DriverTests` and the D-ladder run.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from robot_drivers.conformance import Case, Outcome, run_case
from robot_drivers.driver_type import contract


@dataclass(frozen=True)
class Report:
    """One driver's verdict on its type's suite: every `Outcome`, and the passes, failures and n/a's read from them."""

    name: str
    outcomes: tuple[Outcome, ...]

    @property
    def passed(self) -> list[str]:
        return [outcome.check for outcome in self.outcomes if outcome.result == "pass"]

    @property
    def failed(self) -> list[tuple[str, str]]:
        return [(outcome.check, outcome.detail) for outcome in self.outcomes if outcome.result == "fail"]

    @property
    def na(self) -> list[tuple[str, str]]:
        """The checks that do not apply to this type or driver (never counted as a pass)."""
        return [(outcome.check, outcome.detail) for outcome in self.outcomes if outcome.result == "n/a"]

    @property
    def ok(self) -> bool:
        return not self.failed

    def __bool__(self) -> bool:
        return self.ok

    def __str__(self) -> str:
        return f"{self.name}: {len(self.passed)} pass, {len(self.failed)} fail"


def check(protocol: type, make: Callable[[], Any], *, change: Any = None, refused: Any = None,
          name: str | None = None) -> Report:
    """Run `protocol`'s conformance suite on the drivers `make` builds. `change` / `refused` are the settings
    `configure` must accept / refuse (default: derived from the driver's own settings). `name` labels the report
    (default: the protocol's name)."""
    label = name or protocol.__name__
    case = Case(label, contract(protocol), make=make, change=change, refused=refused)
    return Report(label, tuple(run_case(case)))


__all__ = ["Report", "check"]
