"""`DriverTests`: a driver package adopts the whole ladder in one test class. Imports pytest; the runtime never does.

    from robot_drivers import ServoDriver
    from robot_drivers.testing import DriverTests
    from driver_moteus import MoteusServoDriver, MoteusServoTwin

    class TestMoteus(DriverTests):
        protocol = ServoDriver
        twin = lambda: MoteusServoTwin("hinge")
        replay_bundle = "docs/evidence"

pytest then runs, on that driver, exactly the rulers `DriverRulers` runs (`robot_drivers.driver_rulers`): the type's
conformance suite on the twin, the recorded-session replay and its doctored twin, the mutant twin held red, the inner
seam, and the D0-D4 ladder. The class fields are `DriverSpec`'s, flattened onto the test class (`protocol` replaces
`contract`: the protocol is the contract, docs/peps/0008):

- `protocol` (required): the driver type, a `@driver_type` protocol (`ServoDriver`, `RgbdCameraDriver`, ...).
- `twin` (required): a factory for a fresh firmware-twin driver; `real` (optional) one for the real backend, listed
  for the driver's own gated tests and never run by the rulers; `parts` more backends by name.
- `name`: the driver's name (D0 finds its robot-driver.toml entry by it); default: the class name.
- `replay_bundle`, `session_glob`, `replay`, `doctored_replay`, `mutate_twin`, `change`, `refused`, `notes`, `inner`,
  `inner_contract`, `inner_change`, `inner_refused`, `messages`, `software_only`: as `DriverSpec` documents them.

WHY one class and not DriverSpec + DriverRulers (the 2026-12-11 proposal, §3): two objects to learn for one idea; the
spec's fields are what differ between drivers, so they sit on the test class. `DriverSpec` / `DriverRulers` keep
working (a spec-based test file needs no change); this builds a `DriverSpec` from the fields and runs the same rulers.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any, ClassVar

from robot_drivers.driver_rulers import DriverRulers
from robot_drivers.driver_spec import TWIN, DriverSpec
from robot_drivers.driver_type import contract

_PASSED_THROUGH = ("session_glob", "replay", "doctored_replay", "mutate_twin", "change", "refused", "notes", "inner",
                   "inner_contract", "inner_change", "inner_refused", "messages", "software_only")


class DriverTests(DriverRulers):
    """Inherit, set `protocol` and `twin` (and what else your driver has); every ruler runs against it."""

    protocol: ClassVar[type]
    twin: ClassVar[Callable[[], Any]]
    real: ClassVar[Callable[[], Any] | None] = None
    parts: ClassVar[Mapping[str, Callable[[], Any]]] = {}
    name: ClassVar[str | None] = None
    replay_bundle: ClassVar[str | Path | None] = None

    @property
    def spec(self) -> DriverSpec:  # WHY a property: DriverRulers reads `self.spec`; the fields are the source of truth
        return spec_of(type(self))


def spec_of(tests: type) -> DriverSpec:
    """The `DriverSpec` a `DriverTests` subclass's fields describe. Factories are read off the class, so a plain
    `twin = lambda: ...` is never bound as a method."""
    if not isinstance(getattr(tests, "protocol", None), type):
        raise TypeError(f"{tests.__name__}: set `protocol` to the driver type (ServoDriver, RgbdCameraDriver, ...)")
    twin = getattr(tests, "twin", None)
    if not callable(twin):
        raise TypeError(f"{tests.__name__}: set `twin` to a factory for a fresh firmware-twin driver")
    parts = {**dict(getattr(tests, "parts", {}) or {}), TWIN: twin}
    if tests.real is not None:
        parts["real"] = tests.real
    bundle = tests.replay_bundle
    fields: dict[str, Any] = {key: getattr(tests, key) for key in _PASSED_THROUGH if hasattr(tests, key)}
    return DriverSpec(name=tests.name or tests.__name__, contract=contract(tests.protocol), parts=parts,
                      replay_bundle=None if bundle is None else Path(bundle), **fields)


__all__ = ["DriverTests", "spec_of"]
