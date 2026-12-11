"""The generic driver's `DriverSpec`s: the shared driver rulers (outside and inner) run on it as on any vendor driver.

    from robot_drivers.driver_rulers import DriverRulers
    from robot_drivers.generic_spec import SERVO_SPEC

    class TestGenericServoRulers(DriverRulers):
        spec = SERVO_SPEC

Twin = `GenericFOCDriver` over a rigid joint / `GenericCamera` over the ideal pinhole looking at `IdealScene`; inner = that
model behind JOINT_MODEL / CAMERA_MODEL. No replay bundle: the generic driver copies no device, so there is nothing
recorded to replay (a vendor driver that extends it brings its own).
"""

from __future__ import annotations

from robot_msgs.sensor import CameraSettings

from robot_drivers.camera import CAMERA_RGBD
from robot_models.interfaces.camera_model import camera_model_part
from robot_drivers.driver_spec import DriverSpec
from robot_drivers.generic import GenericCamera, GenericFOCDriver
from robot_models.interfaces.joint_model import joint_model_part
from robot_drivers.servo import SERVO, ServoSettings
from robot_models.joint_model import RigidJointModel
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

SOFTWARE_ONLY = ("no vendor types: its firmware is ours and speaks robot_msgs natively, so there is no robot_msgs <-> "
                 "vendor conversion to round-trip (a vendor driver that extends it brings its codec)")
"""Why D1 does not apply to the generic and Ideal drivers (DriverSpec.software_only)."""


def rigid_hinge():
    """A fresh rigid joint (0.01 kg.m^2) behind JOINT_MODEL, named "hinge", ticking every 1 ms."""
    return joint_model_part(RigidJointModel(), name="hinge", period_s=0.001)


def ideal_lens():
    """A fresh ideal pinhole (64 x 48) looking at the ideal test card, behind CAMERA_MODEL, named "front"."""
    return camera_model_part(PinholeCameraModel.ideal(), IdealScene(), name="front")


SERVO_SPEC = DriverSpec(
    name="generic servo",
    contract=SERVO,
    parts={"twin": lambda: GenericFOCDriver("hinge", model=rigid_hinge())},
    refused=ServoSettings(max_effort=20.0),  # above the board's effort_limit (10 N.m): refused, never clamped
    inner=rigid_hinge,
    software_only=SOFTWARE_ONLY,
)

CAMERA_SPEC = DriverSpec(
    name="generic rgbd camera",
    contract=CAMERA_RGBD,
    parts={"twin": lambda: GenericCamera("front", model=ideal_lens(), kind="rgbd")},
    refused=CameraSettings(exposure_time=1.0),  # above max_exposure_time (0.1 s)
    inner=ideal_lens,
    software_only=SOFTWARE_ONLY,
)

__all__ = ["CAMERA_SPEC", "SERVO_SPEC", "SOFTWARE_ONLY", "ideal_lens", "rigid_hinge"]
