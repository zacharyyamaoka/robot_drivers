"""Which part types have an outside: part type name (a ladder folder) -> its `Contract`.

WHY a map in code (docs/peps/0009-which-types-have-an-outside.md, decision 5): a contract is keyed by what a driver
sees ("servo", "camera/rgbd"), a ladder by the part type ("integrated_servo", "depth_camera"), and nothing joined the
two names but a dict inside the docs generator. Here it is one source the docs read and a test holds to PEP 0009's
table. The rule (decision 1): a part type gets an outside only if a driver talks to it.

    >>> from robot_drivers.by_type import CONTRACT_BY_TYPE, TYPES_WITHOUT_OUTSIDE
    >>> CONTRACT_BY_TYPE["depth_camera"].key
    'camera/rgbd'
    >>> "cable" in TYPES_WITHOUT_OUTSIDE
    True

`COMPUTE` is the one contract with no ladder (a host computer has no part type), so it is not a key here.
"""

from __future__ import annotations

from types import MappingProxyType

from robot_drivers.camera import CAMERA_HYPERSPECTRAL, CAMERA_RGB, CAMERA_RGBD
from robot_drivers.conveyor import CONVEYOR
from robot_models.interfaces.core import Contract
from robot_drivers.encoder import ENCODER
from robot_drivers.gripper import GRIPPER
from robot_drivers.servo import SERVO
from robot_drivers.switch import SWITCH_LIGHT

# WHY read-only: this is the public answer to "does a driver talk to this type?"; a caller mutating it would change
# the docs and every reader in the process.
CONTRACT_BY_TYPE: MappingProxyType[str, Contract] = MappingProxyType({
    "integrated_servo": SERVO,
    "camera": CAMERA_RGB,
    "depth_camera": CAMERA_RGBD,
    "hyperspectral_camera": CAMERA_HYPERSPECTRAL,
    "encoder": ENCODER,
    "gripper": GRIPPER,
    "conveyor": CONVEYOR,
    # WHY "light" -> switch/light (docs/peps/0003): the part type is what is switched, as "depth_camera" -> camera/rgbd;
    # a vacuum or an air valve on the same relay boards joins as "vacuum" -> switch/vacuum.
    "light": SWITCH_LIGHT,
})

# WHY each one (PEP 0009 decisions 3-4): a marker is seen through a camera's outside; a cable carries other parts'
# signals; a motor, gearbox and drive board sit inside an integrated_servo, whose driver is the one talked to; an arm
# (rigid_body_chain) is a robot description assembled from parts, owned by robot_descriptions and sim2real.
TYPES_WITHOUT_OUTSIDE: frozenset[str] = frozenset({
    "aruco_marker",
    "cable",
    "bldc_motor",
    "gearbox",
    "foc_controller",
    "rigid_body_chain",
})

__all__ = ["CONTRACT_BY_TYPE", "TYPES_WITHOUT_OUTSIDE"]
