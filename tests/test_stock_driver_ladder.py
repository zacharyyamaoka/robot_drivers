"""The stock drivers' own ladder rows (robot-driver.toml): the generic and the ideal servo and camera under DriverRulers,
each over the standard robot_models model of its type. The registry runs this file."""

from __future__ import annotations

from robot_drivers import CAMERA_RGBD, SERVO, IdealCamera, IdealServo
from robot_drivers.driver_rulers import DriverRulers
from robot_drivers.driver_spec import DriverSpec
from robot_drivers.generic_spec import CAMERA_SPEC, SERVO_SPEC, ideal_lens, rigid_hinge


class TestGenericServo(DriverRulers):
    spec = SERVO_SPEC


class TestGenericCamera(DriverRulers):
    spec = CAMERA_SPEC


class TestIdealServo(DriverRulers):
    spec = DriverSpec("ideal servo", SERVO, parts={"twin": lambda: IdealServo("hinge")}, inner=rigid_hinge)


class TestIdealCamera(DriverRulers):
    spec = DriverSpec("ideal rgbd camera", CAMERA_RGBD, parts={"twin": lambda: IdealCamera("front", "rgbd")},
                      inner=ideal_lens)
