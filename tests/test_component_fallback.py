"""D3 for a part type with no robot_components class: it goes inside the generated wrapper.

WHY: like_keras.part moved to robot_components.hardware (like_keras A75, 7f7c62a); the fallback still imported the old
path, so every such type (switch/light first) failed D3 with ModuleNotFoundError.
"""

from robot_drivers import SWITCH_LIGHT, IdealSwitch
from robot_drivers.component import COMPONENT_CLASS, check_component, component


def test_switch_has_no_component_class_so_it_uses_the_generated_wrapper():
    assert SWITCH_LIGHT.key not in COMPONENT_CLASS
    part = component(IdealSwitch("lamps"), SWITCH_LIGHT)
    assert type(part).__module__.startswith("robot_components")


def test_switch_passes_d3():
    check_component(IdealSwitch("lamps"), SWITCH_LIGHT)
