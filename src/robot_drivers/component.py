"""DEPRECATED: use `robot_components.component(driver)`. This module is a backward-compatible shim over it.

    from robot_components import component                 # the home of the driver -> component wrapping
    from robot_drivers.component import component          # still works (driver_moteus, driver_realsense, io-monitor, ...)

WHY moved (Zach, 2026-12-11): "robot component almost has like the registry of robot components that you can add to the
system ... everything else is just really kind of like pure functional standard library. And then we only add the
asynchronous stuff ... right at the end". So robot_drivers is plain Python (tests/test_plain_python.py) and
robot_components is the only layer that knows like_keras; its registry (`robot_components.registry`: `component`,
`COMPONENT_CLASS`) is the old body of this module, ported with the same dispatch (docs/peps/0002 amendment 2026-12-11).

What stays here, and why:
- `contract_of(driver)` -> robot_drivers' own Contract (from `CONTRACTS`): plain Python, the outside's knowledge, and
  callers check `contract_of(lamps) is SWITCH_LIGHT`.
- `check_component(driver, contract)`: the D3 ruler the driver repos' tests call.
- the lazy import: without the `component` extra, `import robot_drivers.component` still works and building a component
  raises an ImportError naming the extra.
Remove this module once no importer uses it (driver_moteus, driver_realsense, driver_hikrobot, driver_chnspec,
driver_obsbot, driver_iot_relay, io-monitor, io-diagnostics).
"""

from __future__ import annotations

from typing import Any

from robot_models.interfaces.core import Contract

from robot_drivers import CONTRACTS


def contract_of(driver: Any) -> Contract:
    """The outside `driver` answers, read from its settings type (and a camera's `kind`)."""
    settings_type = type(driver.settings())
    kind = getattr(driver, "kind", "")
    matches = [c for c in CONTRACTS.values() if c.settings_type is settings_type and (not c.kind or c.kind == kind)]
    if len(matches) != 1:
        raise TypeError(f"{type(driver).__name__}: cannot tell its contract from {settings_type.__name__} "
                        f"(kind {kind!r}); pass contract=")
    return matches[0]


_EXTRA_HINT = "robot_drivers.component needs robot_components: pip install 'robot-drivers[component]'"


def _registry() -> Any:
    """robot_components.registry, or an ImportError naming the extra that installs it."""
    import importlib  # noqa: PLC0415

    try:
        # WHY the package first: robot_components.registry may already be cached while the package itself is gone
        importlib.import_module("robot_components")
        return importlib.import_module("robot_components.registry")
    except ModuleNotFoundError as missing:
        if missing.name and missing.name.split(".")[0] == "robot_components":
            raise ImportError(_EXTRA_HINT) from missing
        raise


def component(driver: Any, contract: Contract | None = None, **options: Any) -> Any:
    """Deprecated: `robot_components.component(driver, contract, **options)`. WHY robot_drivers' own contract_of first:
    a caller of this shim gets exactly the Contract it always got (robot_drivers.CONTRACTS), never a re-detection."""
    contract = contract_of(driver) if contract is None else contract
    return _registry().component(driver, contract, **options)


def check_component(driver: Any, contract: Contract) -> None:
    """D3's ruler: the driver inside its type's component publishes its state on the standard ports, with ok
    diagnostics, after one update. Raises AssertionError naming what is missing."""
    part = component(driver, contract)
    out = part.update()
    if contract.key in _registry().COMPONENT_CLASS:
        state = out.current_state
        assert state is not None, f"{type(driver).__name__} in {type(part).__name__}: no current_state after an update"
        assert out.diagnostics is not None and out.diagnostics.level == "ok", (
            f"{type(driver).__name__} in {type(part).__name__}: diagnostics {out.diagnostics}")
    else:
        assert out.read is not None, f"{type(driver).__name__} in {type(part).__name__}: no read after an update"


def __getattr__(name: str) -> Any:
    """`COMPONENT_CLASS` is robot_components.registry's table, read on first use (lazy: the extra may be absent)."""
    if name == "COMPONENT_CLASS":
        return _registry().COMPONENT_CLASS
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["COMPONENT_CLASS", "check_component", "component", "contract_of"]
