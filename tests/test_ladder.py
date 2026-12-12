"""The D-ladder rulers (robot_drivers.ladder) can say yes AND no: each is run on a driver that passes and a mutant that
must fail, so a ruler that passes everything cannot pass this file."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoSettings, ServoState

from robot_drivers import SERVO, IdealCamera, IdealServo
from robot_drivers.component import COMPONENT_CLASS, check_component, component, contract_of
from robot_drivers.driver_rulers import DriverRulers
from robot_drivers.driver_spec import DriverSpec
from robot_drivers.generic_spec import SERVO_SPEC
from robot_drivers.ladder import (LEVELS, MessageCodec, lossy, missing_messages, model_is_standard,
                                  round_trip_mismatches, standard_messages)


def as_vendor(message):
    """A toy vendor: every field to a plain dict (what a vendor SDK's register map looks like)."""
    return {f.name: getattr(message, f.name) for f in dataclasses.fields(message) if f.name != "header"}


def from_vendor(vendor, kind):
    return kind(**vendor)


SAMPLES = (ServoState(name=("hinge",), position=np.array([0.1]), velocity=np.array([0.0]), effort=np.array([0.2])),
           ServoCommand(name=("hinge",), position=np.array([0.05])),
           ServoSettings(max_effort=1.5, max_velocity=2.0))
CODEC = MessageCodec(SAMPLES, as_vendor, from_vendor)


def test_the_levels_are_d0_to_d3_in_order():
    # WHY D3 is the last (2026-12-11): the driver ladder ends at the Protocol; the component rungs are robot_components'
    assert [level.key for level in LEVELS] == ["D0", "D1", "D2", "D3"]
    assert [level.key for level in LEVELS if not level.off_device] == ["D0"]


def test_a_servo_converts_its_state_command_and_settings():
    assert standard_messages(SERVO) == (ServoState, ServoCommand, ServoSettings)


def test_d1_a_faithful_codec_round_trips_and_a_lossy_one_does_not():
    assert round_trip_mismatches(CODEC) == []
    assert len(round_trip_mismatches(lossy(CODEC))) == len(SAMPLES)


def test_d1_a_codec_missing_a_standard_message_is_named():
    assert missing_messages(CODEC, SERVO) == ()
    assert missing_messages(dataclasses.replace(CODEC, samples=SAMPLES[:2]), SERVO) == ("ServoSettings",)


def test_d1_a_conversion_that_drops_a_field_is_named():
    def drops_velocity(vendor, kind):
        return kind(**{k: v for k, v in vendor.items() if k != "max_velocity"})

    (mismatch,) = round_trip_mismatches(dataclasses.replace(CODEC, from_vendor=drops_velocity))
    assert "ServoSettings" in mismatch


def test_the_standard_model_check_says_no_to_a_twin_on_a_private_model():
    assert model_is_standard(SERVO_SPEC.inner()) is None

    class PrivatePhysics:
        model = None

    assert "not a robot_models part" in model_is_standard(PrivatePhysics())


def test_the_deprecated_shim_still_puts_every_twin_inside_its_component():
    servo = component(IdealServo("hinge"))
    assert type(servo).__name__ == COMPONENT_CLASS["servo"]
    camera = component(IdealCamera("front", "rgbd"))
    assert type(camera).__name__ == COMPONENT_CLASS["camera/rgbd"]
    check_component(IdealServo("hinge"), SERVO)
    assert contract_of(IdealCamera("front", "rgb")).key == "camera/rgb"


def test_the_shim_check_component_fails_a_driver_that_publishes_nothing():
    class Mute(IdealServo):
        def read(self):
            return None

    with pytest.raises(AssertionError):
        check_component(Mute("hinge"), SERVO)


class TestGenericServoWithACodec(DriverRulers):
    """The whole ladder on the generic servo with the toy codec: every off-device level runs."""

    spec = dataclasses.replace(SERVO_SPEC, messages=CODEC, software_only=None)


NO_TWIN_MODEL = DriverSpec("servo without its model", SERVO, parts={"twin": lambda: IdealServo("hinge")})


def test_a_driver_without_its_standard_model_fails_d2_twin():
    class Rulers(DriverRulers):
        spec = NO_TWIN_MODEL

    with pytest.raises(AssertionError, match="declare DriverSpec.inner"):
        Rulers().test_the_twin_runs_on_the_standard_model()


def test_d1_does_not_apply_to_a_software_only_driver_and_says_why():
    class Rulers(DriverRulers):
        spec = SERVO_SPEC  # the generic servo: no vendor layer

    with pytest.raises(pytest.skip.Exception, match="D1 does not apply to generic servo: no vendor types"):
        Rulers().test_d1_messages_round_trip()


def test_a_codec_beside_software_only_is_refused():
    with pytest.raises(ValueError, match="contradict"):
        dataclasses.replace(SERVO_SPEC, messages=CODEC)


def test_a_driver_with_neither_still_skips_as_undeclared():
    class Rulers(DriverRulers):
        spec = NO_TWIN_MODEL

    with pytest.raises(pytest.skip.Exception, match="no D1 codec declared yet"):
        Rulers().test_d1_messages_round_trip()
