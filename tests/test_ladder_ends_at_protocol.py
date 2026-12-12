"""Acceptance: the driver ladder ends at the Protocol (D0-D3); the component rungs moved to robot_components (C0-C2).

Frozen before the implementation (2026-12-11); the implementer does not edit it.

Zach, 2026-12-11: "the driver run kind of ends once you wrap it with the driver protocol ... The driver shouldn't really
depend on the component stuff ... it's not really up for the driver to have to focus on getting the components to show
up in robot.dx either then. That is part of this job ... more Unix philosophy"; "all the drivers need to do now is ...
make sure they work alone, make sure they can twin each other, and ... work through the protocol".

- LEVELS are D0, D1, D2, D3 and D3 is "protocol"; no level names like_keras or RobotDx.
- `ladder.check_protocol(driver, contract)`: the driver has every call and attribute of its part type's
  robot_components.driver_protocols Protocol, and the calls answer with the contract's types. It names what is wrong.
- It runs where like_keras cannot be imported (driver_protocols.py is stdlib + robot_msgs).
- DriverRulers carries `test_d3_protocol`, and neither `test_d3_like_keras_component` nor `test_d4_robotdx`.
- The registry's rungs end at D3; `test_d3_protocol` maps to D3; a `test_d4_*` maps to no rung.
"""

from __future__ import annotations

import subprocess
import sys

import pytest

from robot_drivers import CAMERA_RGBD, CAN_BUS, CONVEYOR, GRIPPER, SERVO, SWITCH_LIGHT, IdealCamera, IdealConveyor
from robot_drivers import IdealGripper, IdealServo, IdealSwitch
from robot_drivers.can_bus import IdealCanBus
from robot_drivers.driver_rulers import DriverRulers
from robot_drivers.ladder import LEVELS, check_protocol
from robot_drivers.registry import RUNGS, Declaration, rung_of


def test_the_ladder_ends_at_the_protocol():
    assert [level.key for level in LEVELS] == ["D0", "D1", "D2", "D3"]
    assert LEVELS[-1].title == "protocol"
    for level in LEVELS:
        text = " ".join((level.title, level.what, level.oracle, level.ruler)).lower()
        assert "like_keras" not in text and "robotdx" not in text, level


@pytest.mark.parametrize(("make", "contract"), [
    (lambda: IdealServo("hinge"), SERVO), (lambda: IdealCamera("front", "rgbd"), CAMERA_RGBD),
    (lambda: IdealConveyor("belt"), CONVEYOR), (lambda: IdealSwitch("lamps"), SWITCH_LIGHT),
    (lambda: IdealCanBus("can0"), CAN_BUS), (lambda: IdealGripper("claw"), GRIPPER)], ids=lambda x: getattr(x, "key", ""))
def test_every_ideal_driver_satisfies_its_protocol(make, contract):
    check_protocol(make(), contract)


def test_a_driver_missing_a_call_fails_naming_it():
    class NoCommand:
        def __init__(self):
            self._inner, self.name = IdealServo("hinge"), "hinge"

        def __getattr__(self, name):
            if name == "command":
                raise AttributeError(name)
            return getattr(self._inner, name)

    with pytest.raises(AssertionError, match="command"):
        check_protocol(NoCommand(), SERVO)


def test_a_driver_answering_the_wrong_type_fails():
    class WrongRead(IdealServo):
        def read(self):
            return 0.0

    with pytest.raises(AssertionError, match="read"):
        check_protocol(WrongRead("hinge"), SERVO)


def test_the_protocol_rung_runs_without_like_keras():
    code = ("import sys\n"
            "sys.modules['like_keras'] = None\n"
            "from robot_drivers import SERVO, IdealServo\n"
            "from robot_drivers.ladder import check_protocol\n"
            "check_protocol(IdealServo('hinge'), SERVO)\n"
            "assert not [m for m in sys.modules if m.startswith('like_keras') and sys.modules[m] is not None]\n")
    subprocess.run([sys.executable, "-c", code], check=True)


def test_driver_rulers_end_at_the_protocol():
    assert hasattr(DriverRulers, "test_d3_protocol")
    assert not hasattr(DriverRulers, "test_d3_like_keras_component")
    assert not hasattr(DriverRulers, "test_d4_robotdx")


def test_the_registry_rungs_end_at_d3():
    assert RUNGS == ("D-plug", "D0", "D1", "D2", "D2-inner", "D3")
    driver = Declaration(None, "a driver", ("servo",), "tests/x.py")
    assert rung_of("test_d3_protocol", driver) == "D3"
    assert rung_of("test_d4_robotdx", driver) is None
