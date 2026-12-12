"""Twins: a driver type whose inside is a robot_models physics model. One per part type that has an inner seam.

    from robot_drivers import GenericServoDriver, ServoTwin
    from robot_models.joint_model import RigidJointModel

    isinstance(GenericServoDriver("hinge"), ServoTwin)                           # True: the servo ladder's M0 joint
    isinstance(GenericServoDriver("hinge", model=RigidJointModel()), ServoTwin)  # True: your physics, same driver
    check(ServoTwin, lambda: GenericServoDriver("hinge"))                        # the servo suite, plus "has a model"

| part type | twin | `model` (the physics) | inner seam (robot_models) |
|---|---|---|---|
| servo | `ServoTwin(ServoDriver)` | `JointModel` | JOINT_MODEL |
| camera | `CameraTwin(CameraDriver)` | `CameraModelPart` | CAMERA_MODEL |

A twin answers its type's outside exactly as the real backend does; what it adds is `model`, the physics it pushes on,
as it was handed in. Every twin of a type runs the same robot_models physics by default (the `Generic<Type>Driver`'s M0
rung) and takes any other through `model=`: the servo's slot (`robot_drivers.foc.model_slot`) takes a bare
`JointModel`, a part answering JOINT_MODEL, a stepped callable or a free-running sim, so the hint names the seam, not
every shape it accepts. A real backend's inside is the metal: it has no `model` and is a `ServoDriver`, not a twin.

WHY (Zach, 2026-12-11: "each driver type uses the same robot_models physics on its twin backend; custom models you can
do manually"): the FOC driver's model slot (docs/peps/0004) was the servo's twin seam under a firmware-specific name;
naming it per part type lets a vendor twin (driver_moteus' MoteusServoTwin) and the generic driver share one check.
`FocDriver` stays: a `ServoTwin` that also exposes its firmware's period and the slot (`inner`).
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from robot_models.interfaces.camera_model import CameraModelPart
from robot_models.joint_model import JointModel

from robot_drivers.camera import CameraDriver
from robot_drivers.driver_type import driver_type
from robot_drivers.pages import SERVO_PAGE
from robot_drivers.servo import ServoDriver


@driver_type("servo", page=SERVO_PAGE)
@runtime_checkable
class ServoTwin(ServoDriver, Protocol):
    """A `ServoDriver` that runs on a robot_models joint: `model` is the physics, as handed in."""

    model: JointModel


@runtime_checkable
class CameraTwin(CameraDriver, Protocol):
    """A `CameraDriver` that renders through a robot_models camera model: `model` (CAMERA_MODEL), as handed in.

    Not a `@driver_type` of its own, as `CameraDriver` is not: a camera driver claims a kind (RgbdCameraDriver, ...)."""

    model: CameraModelPart


TWINS: dict[str, type] = {"servo": ServoTwin, "camera": CameraTwin}
"""Part type -> its twin protocol; the keys are the inner seams' (robot_drivers.driver_spec.INNER_SEAMS)."""

__all__ = ["TWINS", "CameraTwin", "ServoTwin"]
