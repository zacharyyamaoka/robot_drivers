"""Acceptance for the GENERIC DRIVER: the stock driver every vendor driver extends.

Frozen before it was built (the builder may not edit this file).

Zach, 2026-12-10: "that's why I feel you need almost like this ideal driver or something, no? A generic driver is what
you need so that you can use it even without like a specific manufacturer's driver. Yeah, very important."

The burger (PEP 0008, PEP 0011): outside contract -> driver -> real | firmware twin -> inner contract -> model. A
generic driver is that middle layer with an IDEAL FIRMWARE and no vendor: a textbook position loop with the settings
table (max_effort, max_velocity, watchdog_timeout) for a servo, an exposure/gain settings table for a camera. It answers
the OUTSIDE contract and pushes on ANY model only through the INNER contract, so swapping the model is one argument.
A vendor driver is then this driver with the vendor's firmware quirks copied in.

    cd ~/robot_drivers && uv run pytest -q tests/test_generic_driver.py
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_msgs.control import JointCommand, ServoCommand
from robot_msgs.sensor import JointState

from robot_drivers import conformance
from robot_drivers.camera import CAMERA_RGBD
from robot_drivers.servo import SERVO


class ContractOnlyJoint:
    """A model reachable ONLY through the JOINT_MODEL contract (no float fast-path attributes): proves the generic
    servo depends on the inner contract, nothing else. Wraps a real inner part and records every command it gets."""

    def __init__(self, inner):
        self._inner = inner
        self.name = inner.name
        self.commands: list[JointCommand] = []

    def command(self, command):
        self.commands.append(command)
        return self._inner.command(command)

    def read(self):
        return self._inner.read()

    def __getattr__(self, attribute):  # the rest of the part surface: settings, configure, status, run, close, ...
        if attribute in ("step", "position_rad", "velocity_rad_s"):
            raise AttributeError(f"{attribute}: the generic servo must use the inner contract, not the fast path")
        return getattr(self._inner, attribute)


def _rigid():
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    return joint_model_part(RigidJointModel(), name="hinge", period_s=0.001)


def _servo(model=None, **options):
    from robot_drivers.generic import GenericServo

    return GenericServo("hinge", model=model if model is not None else _rigid(), **options)


def _models():
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.actuators.servo.joint_models import STEPPABLE, joint_model_of

    yield "rigid", _rigid
    rung = sorted(STEPPABLE)[0]
    yield f"rung:{rung}", lambda: joint_model_part(joint_model_of(rung), name="hinge", period_s=0.001)
    yield "contract_only", lambda: ContractOnlyJoint(_rigid())


@pytest.mark.parametrize("label", [label for label, _ in _models()])
def test_generic_servo_meets_the_outside_contract_over_any_model(label):
    make_model = dict(_models())[label]
    case = conformance.Case(f"generic_servo[{label}]", SERVO, lambda: _servo(make_model()))
    failed = [o for o in conformance.run_case(case) if o.result == "fail"]
    assert not failed, failed


def test_generic_servo_also_runs_over_one_joint_of_a_mujoco_world():
    pytest.importorskip("mujoco")
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.mujoco_world import MujocoWorld

    xml = """<mujoco><worldbody><body name="link"><joint name="hinge" type="hinge" axis="0 0 1"/>
             <geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/></body></worldbody></mujoco>"""
    world = MujocoWorld.from_xml(xml)
    servo = _servo(joint_model_part(world.joint("hinge"), name="hinge"))
    for _ in range(400):
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.5])))
    assert servo.read().position[0] == pytest.approx(0.5, abs=0.02)


def test_only_effort_crosses_into_the_model():
    model = ContractOnlyJoint(_rigid())
    servo = _servo(model)
    for _ in range(50):
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.3])))
    assert model.commands, "the generic servo pushes on the model through JOINT_MODEL commands"
    assert all(isinstance(c, JointCommand) and c.mode == "effort" for c in model.commands)


def test_position_command_settles_on_target_through_its_own_loop():
    servo = _servo()
    trace = []
    for _ in range(2000):
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.5])))
        trace.append(float(servo.read().position[0]))
    assert trace[-1] == pytest.approx(0.5, abs=1e-3), "the firmware's loop settles on the commanded position"
    assert trace[1] < 0.5, "the joint moves through physics, it does not teleport to the target"


def test_max_effort_setting_caps_what_reaches_the_model():
    model = ContractOnlyJoint(_rigid())
    servo = _servo(model)
    servo.configure({"max_effort": 0.2})
    for _ in range(20):
        servo.command(ServoCommand(name=("hinge",), position=np.array([3.0])))
    assert max(abs(c.feedforward_effort) for c in model.commands) <= 0.2 + 1e-9
    assert isinstance(model.read(), JointState)


def test_watchdog_stops_pushing_when_commands_stop():
    """No fresh command for longer than watchdog_timeout: the firmware applies zero effort (and says so)."""
    model = ContractOnlyJoint(_rigid())
    servo = _servo(model)
    servo.configure({"watchdog_timeout": 0.01})
    servo.command(ServoCommand(name=("hinge",), position=np.array([1.0])))
    tick = getattr(servo, "tick", None)
    assert callable(tick), "the generic servo advances time without a command (tick), as a board's loop does"
    for _ in range(50):
        tick()
    assert model.commands[-1].feedforward_effort == 0.0
    assert servo.diagnostics().level in ("warn", "error"), "the watchdog trip is reported, as data"


def test_generic_camera_meets_the_outside_contract_and_drives_the_camera_model():
    from robot_models.interfaces.camera_model import camera_model_part
    from robot_drivers.generic import GenericCamera
    from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

    def make():
        return GenericCamera("front", model=camera_model_part(PinholeCameraModel.ideal(), IdealScene()))

    case = conformance.Case("generic_camera[ideal]", CAMERA_RGBD, make)
    failed = [o for o in conformance.run_case(case) if o.result == "fail"]
    assert not failed, failed

    camera = make()
    bright = camera.read()
    camera.configure({"exposure_time": camera.settings().exposure_time / 4})
    dim = camera.read()
    assert float(np.mean(dim.color.data)) < float(np.mean(bright.color.data)), "less exposure, darker pixels"
    assert np.array_equal(np.asarray(dim.depth.data), np.asarray(bright.depth.data)), "exposure never moves depth"


def test_ideal_parts_are_the_generic_driver_over_an_m0_model():
    """The Ideal* parts keep their names and behaviour (the docs generator and every conformance row read them), but
    they are now the generic driver: same class family, so there is one stock driver per type, not two."""
    from robot_drivers.generic import GenericCamera, GenericServo
    from robot_drivers.ideal import IdealCamera, IdealServo

    assert isinstance(IdealServo("hinge"), GenericServo)
    assert isinstance(IdealCamera("front", "rgbd"), GenericCamera)
    assert math.isfinite(float(IdealServo("hinge").read().position[0]))
