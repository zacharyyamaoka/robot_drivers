"""`robot_drivers.testing.DriverTests`: the same rulers as DriverRulers + DriverSpec, from fields on one test class
(docs/peps/0008). Run here on the stock servo and RGBD camera, the shape the README shows for a driver package."""

from __future__ import annotations

from robot_drivers import (
    CAMERA_RGBD,
    SERVO,
    GenericRgbdCameraDriver,
    GenericServoDriver,
    RgbdCameraDriver,
    ServoDriver,
)
from robot_drivers.driver_rulers import DriverRulers
from robot_drivers.generic_spec import SOFTWARE_ONLY, ideal_lens, rigid_hinge
from robot_drivers.testing import DriverTests, spec_of


class TestGenericServoDriver(DriverTests):
    protocol = ServoDriver
    twin = lambda: GenericServoDriver("hinge")  # noqa: E731  WHY a lambda: the README's shape, read off the class
    inner = rigid_hinge
    software_only = SOFTWARE_ONLY


class TestGenericRgbdCameraDriver(DriverTests):
    protocol = RgbdCameraDriver
    twin = lambda: GenericRgbdCameraDriver("front")  # noqa: E731
    inner = ideal_lens
    software_only = SOFTWARE_ONLY
    replay_bundle = "docs/evidence/not-recorded-yet"


def test_the_fields_build_the_same_spec_driver_rulers_reads():
    spec = spec_of(TestGenericServoDriver)
    assert issubclass(TestGenericServoDriver, DriverRulers)
    assert spec.name == "TestGenericServoDriver" and spec.contract is SERVO
    assert spec.inner is rigid_hinge and spec.software_only == SOFTWARE_ONLY
    assert isinstance(spec.twin(), ServoDriver)  # the lambda was not bound as a method
    camera = spec_of(TestGenericRgbdCameraDriver)
    assert camera.contract is CAMERA_RGBD and str(camera.replay_bundle) == "docs/evidence/not-recorded-yet"
