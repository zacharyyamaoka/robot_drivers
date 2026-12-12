"""A twin must MOVE its own model, not merely declare one (Zach, 2026-12-12: "go move the driver to x position, and
then we can check that it's able to move the thing to that position").

`test_the_twin_runs_on_the_standard_model` only checks the DECLARED `DriverSpec.inner`, built fresh; the outside
checks only `read()`. A twin that declares a standard robot_models model but computes its state from a private second
model passes both. These rulers command the twin through its outside and read the model INSIDE the running twin
(`twin.model`) through robot_models' inner contract.

Acceptance rulers, written red before the code they judge: the decoy mutant (`UnusedModel`: a standard model as
`model`, outside reads from a private twin) must fail, the stock twins must pass."""

from __future__ import annotations

import pytest

from robot_drivers import SERVO, GenericFOCDriver, GenericServoDriver, ServoDriver, check
from robot_drivers.conformance import Case, NotApplicable
from robot_drivers.driver_spec import DriverSpec
from robot_drivers.generic_spec import CAMERA_SPEC, SERVO_SPEC, ideal_lens, rigid_hinge


def _decoy(spec: DriverSpec) -> Case:
    return Case(f"{spec.name} (decoy model)", spec.contract, make=spec.model_mutant)


def test_a_servo_twin_moves_the_model_inside_it():
    from robot_drivers.conformance import check_twin_model

    check_twin_model(SERVO_SPEC.case())
    check_twin_model(Case("ideal servo", SERVO, make=lambda: GenericServoDriver("hinge")))


def test_a_servo_twin_whose_model_is_a_decoy_fails():
    from robot_drivers.conformance import check_twin_model

    with pytest.raises(AssertionError, match=r"the model inside the twin moved .* deg"):
        check_twin_model(_decoy(SERVO_SPEC))


def test_the_decoy_is_declared_standard_and_answers_the_outside():
    """The mutant is the hard case: its `model` is a standard robot_models joint and its outside still tracks, so the
    older rulers (standard model, command) cannot tell it apart."""
    from robot_drivers.driver_spec import UnusedModel
    from robot_drivers.ladder import model_is_standard

    decoy = SERVO_SPEC.model_mutant()
    assert isinstance(decoy, UnusedModel)
    assert model_is_standard(decoy.model) is None
    assert "command" in check(ServoDriver, SERVO_SPEC.model_mutant).passed


def test_a_camera_twin_renders_through_the_model_inside_it():
    from robot_drivers.conformance import check_twin_model

    check_twin_model(CAMERA_SPEC.case())


def test_a_camera_twin_whose_model_is_a_decoy_fails():
    from robot_drivers.conformance import check_twin_model

    with pytest.raises(AssertionError, match="the model inside the twin"):
        check_twin_model(_decoy(CAMERA_SPEC))


def test_a_part_type_with_no_twin_protocol_is_not_applicable():
    from robot_drivers import GRIPPER, GenericGripperDriver
    from robot_drivers.conformance import check_twin_model

    with pytest.raises(NotApplicable, match="no Twin protocol"):
        check_twin_model(Case("gripper", GRIPPER, make=lambda: GenericGripperDriver("claw")))


def test_a_servo_without_a_model_is_not_a_twin():
    from robot_drivers.conformance import NotATwin, check_twin_model

    def metal():
        driver = GenericFOCDriver("hinge", model=rigid_hinge())
        del driver.model
        return driver

    with pytest.raises(NotATwin, match="no `model`"):
        check_twin_model(Case("metal", SERVO, make=metal))


def test_check_reports_the_twin_model_check():
    report = check(ServoDriver, lambda: GenericServoDriver("hinge"))
    assert "twin_model" in report.passed
    decoy = check(ServoDriver, SERVO_SPEC.model_mutant)
    assert [name for name, _ in decoy.failed] == ["twin_model"]


def test_camera_decoy_uses_a_fresh_standard_lens():
    decoy = CAMERA_SPEC.model_mutant()
    assert type(decoy.model) is type(ideal_lens())
    assert decoy.model is not decoy._part.model


def test_a_servo_twin_whose_outside_does_not_read_its_model_fails():
    """The second half: the model moved, but `read()` reports something else (here, twice the model's motion)."""
    from dataclasses import replace

    from robot_drivers.conformance import check_twin_model

    class Exaggerating(GenericFOCDriver):
        def _read(self):
            state = super()._read()
            return replace(state, position=state.position * 2.0)

    with pytest.raises(AssertionError, match=r"read\(\) and the model inside the twin disagree by .* deg"):
        check_twin_model(Case("exaggerating", SERVO, make=lambda: Exaggerating("hinge", model=rigid_hinge())))


def test_a_camera_with_auto_exposure_is_set_to_manual_in_the_same_configure():
    """A real camera's twin (driver_obsbot's) refuses a fixed exposure while auto exposure is on: the rule turns it off
    in the same configure, as a person would, instead of reporting the refusal as a failure."""
    from dataclasses import replace

    from robot_drivers import CAMERA_RGBD
    from robot_drivers.conformance import check_twin_model
    from robot_drivers.generic import GenericCamera

    class AutoExposing(GenericCamera):
        auto = True

        def _settings(self):
            return replace(super()._settings(), auto_exposure=self.auto)

        def _apply(self, changes):
            self.auto = changes.pop("auto_exposure", self.auto)
            if "exposure_time" in changes and self.auto:
                raise ValueError("exposure_time is inactive while auto exposure is on")
            super()._apply(changes)

    check_twin_model(Case("auto", CAMERA_RGBD, make=lambda: AutoExposing("front", model=ideal_lens())))


def test_the_camera_comparison_survives_gamma_and_noise_but_not_an_unrelated_frame():
    """WHY (2026-12-12): driver_realsense's honest twin develops the model's frame through gamma and sensor noise
    (Pearson 0.90-0.96); a frame the model did not draw, or two flat frames, must still score below the bar."""
    import numpy as np
    from robot_drivers.conformance import CAMERA_ALIKE, _correlation, _ranks

    rng = np.random.default_rng(0)
    linear = np.linspace(0.0, 0.03, 64 * 48).reshape(48, 64) + rng.normal(0.0, 0.002, (48, 64)).clip(0)
    developed = np.round(255 * np.clip(linear / 0.03, 0, 1) ** (1 / 2.2) + rng.normal(0.0, 6.0, linear.shape))
    assert _correlation(_ranks(developed), _ranks(linear)) >= CAMERA_ALIKE
    assert _correlation(_ranks(rng.random((48, 64))), _ranks(linear)) < CAMERA_ALIKE
    assert _correlation(_ranks(np.zeros((48, 64))), _ranks(np.ones((48, 64)))) == 0.0
