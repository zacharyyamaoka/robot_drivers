"""The FOC driver ruler: what every FOC driver must pass, contract only (docs/peps/0004). Imports pytest; the runtime
never does.

In a driver package's tests::

    from robot_drivers.foc_rulers import FocDriverRulers

    class TestMoteusIsAFocDriver(FocDriverRulers):
        def make_driver(self, model):
            return MoteusServoPart("hinge", model=model)

Every test runs once per model in `MODELS`, the SAME model objects for every driver (Zach, 2026-12-11: "All foc
drivers are of the type FOC Driver and they have the same outside and inside contract"): a bare float rigid joint, a
JOINT_MODEL part over rigid, over a servo ladder rung and over one joint of a MuJoCo world, a stepped callable
(`SteppedRigidJoint`), a plain function, and a free-running model on the ruler's own clock.

- `test_is_a_foc_driver`: `isinstance(driver, FocDriver)`, the model it holds is the one handed in, its slot an
  `InnerModel`;
- `test_meets_the_servo_outside`: every SERVO conformance check (`robot_drivers.conformance`; n/a is not a failure);
- `test_drives_its_model_to_a_position`: a held position command lands within `TOLERANCE_RAD` in `SETTLE_S`, and what
  the driver reads is what its slot reads (the driver sees its joint only through the slot);
- `test_reset_puts_the_model_back`: the reset utility brings the model back to rest at 0;
- `test_something_that_is_no_model_is_refused`: TypeError, at construction.

The firmware between the two contracts is the driver's own: nothing here checks gains, rates or tracking shape.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any, ClassVar

import numpy as np
import pytest
from robot_msgs.control import JointCommand, JointPhysics, ServoCommand
from robot_msgs.sensor import JointState

from robot_drivers.conformance import Case, run_case
from robot_drivers.foc import FocDriver
from robot_drivers.servo import SERVO

NAME = "hinge"
PHYSICS = JointPhysics(inertia_kg_m2=0.01, damping_nm_s_rad=0.05)
TICK_S = 0.001  # the parts' own tick
TARGET_RAD = 0.2
SETTLE_S = 1.0
TOLERANCE_RAD = 0.02
MUJOCO_XML = """<mujoco><worldbody><body name="link"><joint name="hinge" type="hinge" axis="0 0 1"/>
<geom type="box" size="0.1 0.02 0.02" pos="0.1 0 0" mass="1"/></body></worldbody></mujoco>"""


class RulerClock:
    """The world's clock for a free-running model: it moves one driver period after each command (the contract's "a
    simulated servo advances one period_s per command()"), whatever clock the driver keeps inside."""

    def __init__(self) -> None:
        self.now_s = 0.0

    def __call__(self) -> float:
        return self.now_s

    def advance(self, seconds: float) -> None:
        self.now_s += float(seconds)


def _rigid_float(clock: RulerClock) -> Any:
    from robot_models.joint_model import RigidJointModel

    return RigidJointModel(inertia_kg_m2=PHYSICS.inertia_kg_m2, damping_nm_s_rad=PHYSICS.damping_nm_s_rad)


def _rigid_part(clock: RulerClock) -> Any:
    from robot_models.interfaces.joint_model import joint_model_part

    return joint_model_part(_rigid_float(clock), name=NAME, period_s=TICK_S)


def _rung_part(clock: RulerClock) -> Any:
    from robot_models.actuators.servo.joint_models import STEPPABLE, joint_model_of
    from robot_models.interfaces.joint_model import joint_model_part

    return joint_model_part(joint_model_of(sorted(STEPPABLE)[0]), name=NAME, period_s=TICK_S)


def _mujoco_part(clock: RulerClock) -> Any:
    pytest.importorskip("mujoco")
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.mujoco_world import MujocoWorld

    return joint_model_part(MujocoWorld.from_xml(MUJOCO_XML).joint(NAME), name=NAME)


def _stepped(clock: RulerClock) -> Any:
    from robot_models.interfaces.signatures import SteppedRigidJoint

    return SteppedRigidJoint(physics=PHYSICS, name=NAME)


def _function(clock: RulerClock) -> Any:
    joints = [_rigid_float(clock)]

    def hinge(command: JointCommand, /, *, dt_s: float) -> JointState:
        joint = joints[0]
        joint.step(command.feedforward_effort, dt_s)
        return JointState(name=(NAME,), position=[joint.position_rad], velocity=[joint.velocity_rad_s],
                          effort=[command.feedforward_effort])

    # WHY a reset attribute: a plain function with none cannot be reset, and the reset check would rightly fail it
    hinge.reset = lambda: joints.__setitem__(0, _rigid_float(clock))  # type: ignore[attr-defined]
    return hinge


def _free_running(clock: RulerClock) -> Any:
    from robot_models.interfaces.signatures import FreeRunning

    return FreeRunning(_stepped(clock), dt_s=TICK_S, clock=clock)


MODELS: dict[str, Callable[[RulerClock], Any]] = {
    "rigid_float": _rigid_float, "rigid_part": _rigid_part, "rung_part": _rung_part, "mujoco_part": _mujoco_part,
    "stepped": _stepped, "function": _function, "free_running": _free_running,
}


def _position(driver: Any) -> float:
    return float(np.asarray(driver.read().position, dtype=float)[0])


class FocDriverRulers:
    """Inherit and define `make_driver(model)`: a fresh, open FOC driver named "hinge" over `model`, in simulation.
    `change` / `refused`: the settings `configure` must accept / refuse (None: the conformance suite derives them)."""

    change: ClassVar[Any] = None
    refused: ClassVar[Any] = None

    def make_driver(self, model: Any) -> Any:
        raise NotImplementedError("a FocDriverRulers subclass defines make_driver(model)")

    @pytest.fixture(params=list(MODELS))
    def made(self, request):
        clock = RulerClock()
        model = MODELS[request.param](clock)
        driver = self.make_driver(model)
        yield driver, model, clock
        driver.close()

    def _hold(self, driver: Any, clock: RulerClock, position: float, seconds: float) -> None:
        command = ServoCommand(name=(NAME,), position=np.array([position]))
        for _ in range(max(1, round(seconds / driver.period_s))):
            driver.command(command)
            clock.advance(driver.period_s)

    def test_is_a_foc_driver(self, made):
        from robot_models.interfaces.signatures import InnerModel

        driver, model, _ = made
        assert isinstance(driver, FocDriver), f"{type(driver).__name__} is not a FocDriver (SERVO + model slot)"
        assert driver.model is model, "the driver holds the model it was handed"
        assert isinstance(driver.inner, InnerModel), "the slot is robot_models' InnerModel"

    @pytest.mark.parametrize("model", list(MODELS))
    def test_meets_the_servo_outside(self, model):
        if model == "free_running":
            # WHY: its world clock is the ruler's, and the conformance suite drives only the driver, so the model never
            # moves there; test_drives_its_model_to_a_position runs it on that clock.
            pytest.skip("n/a: a free-running model needs the world's clock to move; the drive test covers it")
        case = Case(f"{type(self).__name__}[{model}]", SERVO, lambda: self.make_driver(MODELS[model](RulerClock())),
                    change=self.change, refused=self.refused)
        failed = [f"{o.check}: {o.detail}" for o in run_case(case) if o.result == "fail"]
        assert not failed, failed

    def test_drives_its_model_to_a_position(self, made):
        driver, _, clock = made
        self._hold(driver, clock, TARGET_RAD, SETTLE_S)
        position = _position(driver)
        assert math.isclose(position, TARGET_RAD, abs_tol=TOLERANCE_RAD), f"at {position} rad, held {TARGET_RAD}"
        through_slot = driver.inner.read()
        assert through_slot is not None, "the slot has computed the joint"
        assert math.isclose(float(np.asarray(through_slot.position)[0]), position, abs_tol=1e-9), \
            "the driver reads its joint through the slot"

    def test_reset_puts_the_model_back(self, made):
        driver, _, clock = made
        self._hold(driver, clock, TARGET_RAD, 0.2)
        assert abs(_position(driver)) > 1e-3, "it moved before the reset"
        assert driver.run("reboot").ok
        assert math.isclose(_position(driver), 0.0, abs_tol=1e-9), "back at its start"

    def test_something_that_is_no_model_is_refused(self):
        with pytest.raises(TypeError):
            self.make_driver(object())


__all__ = ["FocDriverRulers", "MODELS", "RulerClock"]
