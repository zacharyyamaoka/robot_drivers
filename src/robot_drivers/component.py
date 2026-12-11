"""Any driver as a like_keras component: the D3 rung, done once for every driver.

    from robot_msgs.control import ServoCommand
    import numpy as np
    from robot_drivers import IdealServo
    from robot_drivers.component import component

    servo = component(IdealServo("hinge"))               # robot_components.ServoComponent, the driver inside
    out = servo.update(set_state=ServoCommand(name=("hinge",), position=np.array([0.05])))
    print(type(servo).__name__, out.current_state.name, out.diagnostics.level)

The chain (Zach, 2026-12-10): RobotModel (robot_models) -> <Vendor>Driver (driver_moteus' MoteusServoPart, whose twin
backend runs on a RobotModel) -> RobotDriver (this package's protocol per part type) -> RobotComponent (like_keras, by
robot_components) -> and above it all RobotPart (robotparts: the datasheet). This module is the last arrow.

WHY reuse, never rewrite (Zach, 2026-12-10: "robot_drivers may know about like_keras ... gets the wrapping from
robot_components"): the components themselves are robot_components' (ServoComponent, CameraComponent,
RgbdCameraComponent, ConveyorComponent, HyperspectralCameraComponent, SwitchComponent, CanBusComponent: standard robot
ports, the driver reached only through its protocol, diagnostics inside). A part type robot_components has no class for
yet (gripper, encoder, compute, ...) falls back to like_keras' generated per-contract wrapper (`robot_components.hardware.part_component`), which passes the part's own answers on.
"""

from __future__ import annotations

from typing import Any

from robot_models.interfaces.core import Contract

from robot_drivers import CONTRACTS

# WHY keys and class names, not the classes: importing this module must not need like_keras until a component is built.
COMPONENT_CLASS = {"servo": "ServoComponent", "conveyor": "ConveyorComponent", "camera/rgb": "CameraComponent",
                   "camera/rgbd": "RgbdCameraComponent", "camera/hyperspectral": "HyperspectralCameraComponent",
                   "switch/light": "SwitchComponent", "can_bus": "CanBusComponent"}
"""The robot_components class each outside's driver goes inside; any other key uses robot_components.hardware's generated wrapper."""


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


def _robot_components(module: str = "robot_components") -> Any:
    """`module` from robot_components, or an ImportError naming the extra that installs it."""
    import importlib  # noqa: PLC0415

    try:
        return importlib.import_module(module)
    except ModuleNotFoundError as missing:
        if missing.name and missing.name.split(".")[0] == "robot_components":
            raise ImportError(_EXTRA_HINT) from missing
        raise


def component(driver: Any, contract: Contract | None = None, **options: Any) -> Any:
    """`driver` inside the like_keras component of its part type. `options` go to the component (robot_components:
    its Config fields; like_keras' wrapper: `robot`, `hz`)."""
    contract = contract_of(driver) if contract is None else contract
    name = COMPONENT_CLASS.get(contract.key)
    if name is None:
        # WHY robot_components.hardware: like_keras.part moved there (like_keras A75, 7f7c62a).
        return _robot_components("robot_components.hardware").part_component(driver, contract, **options)
    return getattr(_robot_components(), name)(driver=driver, **options)


def check_component(driver: Any, contract: Contract) -> None:
    """D3's ruler: the driver inside its type's component publishes its state on the standard ports, with ok
    diagnostics, after one update. Raises AssertionError naming what is missing."""
    part = component(driver, contract)
    out = part.update()
    if contract.key in COMPONENT_CLASS:
        state = out.current_state
        assert state is not None, f"{type(driver).__name__} in {type(part).__name__}: no current_state after an update"
        assert out.diagnostics is not None and out.diagnostics.level == "ok", (
            f"{type(driver).__name__} in {type(part).__name__}: diagnostics {out.diagnostics}")
    else:
        assert out.read is not None, f"{type(driver).__name__} in {type(part).__name__}: no read after an update"


__all__ = ["COMPONENT_CLASS", "check_component", "component", "contract_of"]
