"""D3 for a part type with no robot_components class: it goes inside the generated wrapper.

WHY: like_keras.part moved to robot_components.hardware (like_keras A75, 7f7c62a); the fallback still imported the old
path, so every such type (switch/light first) failed D3 with ModuleNotFoundError. The switch has its own class since
2026-12-10 (robot_components.SwitchComponent), so the gripper stands in for "a type with no class" here.
"""

from robot_drivers import GRIPPER, SWITCH_LIGHT, IdealGripper, IdealSwitch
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
