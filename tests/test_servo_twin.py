"""`ServoTwin`: a servo driver whose inside is a robot_models physics model, the FOC driver's model slot generalized to
the part type (Zach, 2026-12-11: "each driver type uses the same robot_models physics on its twin backend; custom models
you can do manually"). `CameraTwin` is the camera's analogue.

Acceptance rulers, written red before the code they judge."""

from __future__ import annotations

import typing

import numpy as np
from robot_models.interfaces.camera_model import CameraModelPart
from robot_models.joint_model import JointModel, RigidJointModel
from robot_msgs.control import ServoCommand

from robot_drivers import (
    FocDriver,
    GenericFOCDriver,
    GenericRgbdCameraDriver,
    GenericServoDriver,
    ServoDriver,
    check,
    describe,
)
from robot_drivers.driver_spec import INNER_SEAMS


def test_servo_twin_is_a_servo_driver_with_a_model():
    from robot_drivers import ServoTwin

    assert ServoDriver in ServoTwin.__mro__
    assert "model" in ServoTwin.__protocol_attrs__ and "__contract__" not in ServoTwin.__protocol_attrs__
    assert typing.get_type_hints(ServoTwin)["model"] is JointModel


def test_the_generic_servo_driver_is_a_servo_twin_by_default_and_with_any_model():
    from robot_drivers import ServoTwin

    default = GenericServoDriver("hinge")
    assert isinstance(default, ServoTwin) and default.model is not None
    rigid = RigidJointModel()
    custom = GenericServoDriver("hinge", model=rigid)
    assert isinstance(custom, ServoTwin) and custom.model is rigid
    custom.command(ServoCommand(name=("hinge",), position=np.array([0.1])))
    assert rigid.position_rad != 0.0  # the custom physics is what moved


def test_a_servo_driver_without_a_model_is_not_a_twin():
    from robot_drivers import ServoTwin

    metal = GenericServoDriver("hinge")
    del metal.model  # what a real backend looks like from outside: the same calls, no model
    assert isinstance(metal, ServoDriver) and not isinstance(metal, ServoTwin)
    report = check(ServoTwin, lambda: _without_model(GenericServoDriver("hinge")))
    assert not report.ok and any(name == "surface" and "model" in why for name, why in report.failed)


def _without_model(driver):
    del driver.model
    return driver


def test_servo_twin_describes_the_servo_and_checks_the_generic_driver():
    from robot_drivers import ServoTwin

    twin, servo = describe(ServoTwin), describe(ServoDriver)
    assert twin.protocol is ServoTwin
    assert (twin.part_type, twin.settings_type, twin.read_type, twin.command_type, twin.utilities, twin.page) == (
        servo.part_type, servo.settings_type, servo.read_type, servo.command_type, servo.utilities, servo.page)
    assert check(ServoTwin, lambda: GenericServoDriver("hinge")).ok


def test_every_foc_driver_is_a_servo_twin():
    from robot_drivers import ServoTwin

    assert ServoTwin in FocDriver.__mro__
    driver = GenericFOCDriver("hinge", model=RigidJointModel())
    assert isinstance(driver, FocDriver) and isinstance(driver, ServoTwin)


def test_twins_by_part_type_match_the_inner_seams():
    from robot_drivers import TWINS, CameraTwin, ServoTwin

    assert TWINS == {"servo": ServoTwin, "camera": CameraTwin}
    assert set(TWINS) == set(INNER_SEAMS)


def test_the_generic_camera_is_a_camera_twin():
    from robot_drivers import CameraTwin

    camera = GenericRgbdCameraDriver("cam")
    assert isinstance(camera, CameraTwin) and isinstance(camera.model, CameraModelPart)
    assert typing.get_type_hints(CameraTwin)["model"] is CameraModelPart
