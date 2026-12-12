"""The FOC DRIVER type: one outside contract, one inside contract, many implementations (docs/peps/0004).

    from robot_drivers.foc import FocDriver, model_slot
    from robot_drivers.generic import GenericFOCDriver

    driver = GenericFOCDriver("hinge", model=RigidJointModel())   # or driver_moteus' MoteusServoPart(..., model=...)
    isinstance(driver, FocDriver)                                 # True: SERVO outside, the model slot inside

Zach, 2026-12-11: "All foc drivers are of the type FOC Driver and they have the same outside and inside contract.
GenericFOCDriver is what it should kinda be called, it is just one possible implementation there."

- **Outside**: the SERVO port (`robot_drivers.servo`): `ServoCommand` in, `ServoState` out, `ServoConfig`,
  `diagnostics()`, the utilities (check_comms, reset, identify).
- **Inside**: the `model` slot. A FOC driver's firmware pushes on its joint only through robot_models' one adapter,
  `InnerModel` (robot_models docs/peps/0013), built here by `model_slot`. Anything with the `joint_model` signature
  plugs in, the same object into every FOC driver: a part answering JOINT_MODEL (`joint_model_part(...)` over rigid, a
  servo ladder rung, one joint of a MuJoCo world), a stepped callable (`SteppedRigidJoint`, a plain function), a
  free-running model (`FreeRunning`), or a bare float `JointModel` (`RigidJointModel()`, a rung's `.joint_model()`),
  which the slot puts behind JOINT_MODEL first.

What differs between FOC drivers is only the firmware between the two: `GenericFOCDriver` runs a textbook loop,
driver_moteus' `MoteusServoPart` runs the moteus board's own loop (Zach: "they are different code ... the driver moteus
one needs to be updated to use the same model slot"). A real backend answers the same outside; its inside is the metal,
so it has no model slot and is a `ServoDriver`, not a `FocDriver`. Since 2026-12-11 every FOC driver is a `ServoTwin`
(robot_drivers.twin), the slot generalized to the part type. The shared ruler is `robot_drivers.foc_rulers`.
"""

from __future__ import annotations

from typing import Any, Protocol, runtime_checkable

from robot_models.interfaces.signatures import InnerModel

from robot_drivers.twin import ServoTwin


@runtime_checkable
class FocDriver(ServoTwin, Protocol):
    """SERVO on the outside; on the inside, `model` (as it was handed in) pushed only through `inner` (`model_slot`).

    A `ServoTwin` (robot_drivers.twin) that also exposes the slot and its firmware's period."""

    model: Any  # WHY Any, not ServoTwin's JointModel: the slot takes every shape model_slot documents
    inner: InnerModel
    period_s: float


def is_float_joint(model: Any) -> bool:
    """A bare float `JointModel` (`position_rad`, `velocity_rad_s`, `step(torque, dt)`) and nothing more: not a part
    (command / read), not free-running (write / read), not a stepped callable. The slot wraps it in JOINT_MODEL."""
    if model is None or isinstance(model, InnerModel) or callable(model):
        return False
    if callable(getattr(model, "read", None)):
        return False
    return callable(getattr(model, "step", None)) and hasattr(model, "position_rad") and hasattr(model, "velocity_rad_s")


def own_tick_s(model: Any) -> float | None:
    """The model's own tick (a part's `period_s`), None for a model the driver clocks (a bare float joint, a stepped
    callable, a free-running one). A FOC driver runs its firmware in whole periods of this tick."""
    if model is None or is_float_joint(model):
        return None
    period_s = InnerModel.of(model).period_s
    return None if period_s is None else float(period_s)


def model_slot(model: Any, *, name: str | None = None, period_s: float | None = None) -> InnerModel:
    """The one model slot every FOC driver takes: `model` as robot_models' `InnerModel` (push / read / settings / reset).

    A bare float `JointModel` goes behind JOINT_MODEL first (`joint_model_part`, named `name`, else its own name, else
    "joint"; ticking `period_s`, default the part's own: a MuJoCo joint's timestep, else 1 ms). Anything else is
    `InnerModel.of(model)`; something that is no model is a TypeError naming what would be."""
    if is_float_joint(model):
        from robot_models.interfaces.joint_model import joint_model_part

        model = joint_model_part(model, name=name or getattr(model, "name", None) or "joint", period_s=period_s)
    return InnerModel.of(model)


__all__ = ["FocDriver", "is_float_joint", "model_slot", "own_tick_s"]
