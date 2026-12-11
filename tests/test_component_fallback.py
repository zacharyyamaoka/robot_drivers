"""D3 for a part type with no robot_components class: it goes inside the generated wrapper.

WHY: like_keras.part moved to robot_components.hardware (like_keras A75, 7f7c62a); the fallback still imported the old
path, so every such type (switch/light first) failed D3 with ModuleNotFoundError. The switch has its own class since
2026-12-10 (robot_components.SwitchComponent), and so has the CAN bus (robot_components.CanBusComponent), so the
gripper stands in for "a type with no class" here.
"""

import pytest

from robot_drivers import CAN_BUS, GRIPPER, SWITCH_LIGHT, IdealGripper, IdealSwitch
from robot_drivers.can_bus import IdealCanBus
from robot_drivers.component import COMPONENT_CLASS, check_component, component


def test_a_type_with_no_component_class_uses_the_generated_wrapper():
    assert GRIPPER.key not in COMPONENT_CLASS
    part = component(IdealGripper("claw"), GRIPPER)
    assert type(part).__module__.startswith("robot_components")
    check_component(IdealGripper("claw"), GRIPPER)


def test_switch_goes_inside_switch_component_and_passes_d3():
    import robot_components

    assert COMPONENT_CLASS[SWITCH_LIGHT.key] == "SwitchComponent"
    assert type(component(IdealSwitch("lamps"), SWITCH_LIGHT)) is robot_components.SwitchComponent
    check_component(IdealSwitch("lamps"), SWITCH_LIGHT)


def test_can_bus_goes_inside_can_bus_component_and_passes_d3():
    import robot_components

    assert COMPONENT_CLASS[CAN_BUS.key] == "CanBusComponent"
    assert type(component(IdealCanBus("can0"), CAN_BUS)) is robot_components.CanBusComponent
    check_component(IdealCanBus("can0"), CAN_BUS)


def test_without_robot_components_the_error_names_the_extra(monkeypatch):
    """robot-components is the optional extra `component` (2026-12-11): without it, building a component says how to
    install it, and `import robot_drivers` / `robot_drivers.component` still work."""
    import sys

    from robot_drivers import IdealServo
    from robot_drivers.component import component

    monkeypatch.setitem(sys.modules, "robot_components", None)
    with pytest.raises(ImportError, match=r"robot-drivers\[component\]"):
        component(IdealServo("hinge"))
