"""The stock drivers' own ladder rows (robot-driver.toml): the generic and the ideal servo and camera under DriverRulers,
each over the standard robot_models model of its type. The registry runs this file."""

from __future__ import annotations

import pytest

from robot_drivers import CAMERA_RGBD, SERVO, IdealCamera, IdealServo
from robot_drivers.driver_rulers import DriverRulers
from robot_drivers.driver_spec import DriverSpec
from robot_drivers.generic_spec import CAMERA_SPEC, SERVO_SPEC, ideal_lens, rigid_hinge

# WHY xfail, strict (2026-12-11, the D4 lane): RobotDx reads a camera's component through like_keras' wire, and the LKF codec carries
# arrays as float64 / int64 only (like_keras codec.NUMBER), so a robot_msgs Image (uint8 rgb8) comes back float64 and robot_msgs
# refuses it ("Image.data has dtype float64, encoding rgb8 needs uint8"). A real like_keras gap, not this driver's: strict, so the
# day like_keras keeps the dtype this turns XPASS and must be removed.
LKF_IMAGE_GAP = pytest.mark.xfail(strict=True, raises=ValueError,
                                  reason="like_keras' LKF wire decodes a uint8 Image as float64 (codec.NUMBER is f8/i8 only)")


class CameraD4Gap:
    """Mixed in before DriverRulers by a camera's rulers: its D4 is the known like_keras gap above. WHY a new function and not
    the mark on DriverRulers.test_d4_robotdx itself: a mark stored on the shared function would mark every driver's D4."""

    @LKF_IMAGE_GAP
    def test_d4_robotdx(self):
        DriverRulers.test_d4_robotdx(self)


class TestGenericServo(DriverRulers):
    spec = SERVO_SPEC


class TestGenericCamera(CameraD4Gap, DriverRulers):
    spec = CAMERA_SPEC


class TestIdealServo(DriverRulers):
    spec = DriverSpec("ideal servo", SERVO, parts={"twin": lambda: IdealServo("hinge")}, inner=rigid_hinge)


class TestIdealCamera(CameraD4Gap, DriverRulers):
    spec = DriverSpec("ideal rgbd camera", CAMERA_RGBD, parts={"twin": lambda: IdealCamera("front", "rgbd")},
                      inner=ideal_lens)
