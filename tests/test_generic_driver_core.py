"""The generic driver beyond its frozen acceptance (tests/test_generic_driver.py): its firmware's pure core, its settings
table's refusals, its DriverSpec under the shared driver rulers, and that IdealServo is still the ideal drive.

    cd ~/robot_drivers && uv run pytest -q tests/test_generic_driver_core.py
"""

from __future__ import annotations

import copy
import math

import numpy as np
import pytest
from robot_msgs.control import ServoCommand

from robot_drivers.driver_rulers import DriverRulers
from test_stock_driver_ladder import CameraD4Gap
from robot_drivers.generic import (
    FirmwareSettings,
    FirmwareState,
    GenericServo,
    PdLoop,
    latch,
    sense,
    step,
)
from robot_drivers.generic_spec import CAMERA_SPEC, SERVO_SPEC, rigid_hinge
from robot_drivers.servo import ServoSettings


class TestGenericServoRulers(DriverRulers):
    spec = SERVO_SPEC


class TestGenericCameraRulers(CameraD4Gap, DriverRulers):
    spec = CAMERA_SPEC


def _state(**settings) -> FirmwareState:
    table = FirmwareSettings(**{"max_effort": 4.0, "max_velocity": 2.0, "watchdog_timeout": 0.1, **settings})
    return FirmwareState(settings=table, loop=PdLoop())


def _to(position_rad: float, **fields) -> ServoCommand:
    return ServoCommand(name=("hinge",), position=np.array([position_rad]), **fields)


# ---------------------------------------------------------------------------------------------- the pure core


def test_step_returns_a_new_state_and_leaves_its_input_untouched():
    before = sense(_state(), 0.0, 0.0)
    kept = copy.deepcopy(before)
    after, effort = step(before, _to(0.5), 0.001)
    assert before == kept
    assert after is not before and after.command is not None and effort > 0.0


def test_the_setpoint_ramps_at_max_velocity():
    state = sense(_state(max_velocity=1.0), 0.0, 0.0)
    state, _ = step(state, _to(0.5), 0.01)
    assert state.setpoint_rad == pytest.approx(0.01)  # 1 rad/s x 10 ms, not the whole 0.5 rad


def test_command_stiffness_and_damping_replace_the_gains():
    state = sense(_state(max_velocity=100.0), 0.0, 0.0)
    _, default = step(state, _to(0.01), 0.01)
    _, stiff = step(state, _to(0.01, stiffness=np.array([200.0]), damping=np.array([0.0])), 0.01)
    assert default == pytest.approx(25.0 * 0.01)  # arrived in one period: kp e, the velocity ref is the command's 0
    assert stiff == pytest.approx(200.0 * 0.01)


def test_feedforward_adds_and_the_command_max_effort_caps():
    state = sense(_state(), 0.0, 0.0)
    _, pushed = step(state, _to(0.0, feedforward_effort=np.array([0.3])), 0.001)
    _, capped = step(state, _to(3.0, max_effort=np.array([0.1])), 0.001)
    assert pushed == pytest.approx(0.3)
    assert capped == pytest.approx(0.1)


def test_velocity_mode_has_no_position_term():
    state = sense(_state(), 5.0, 0.0)  # far from anywhere: a position term would dominate
    _, effort = step(state, _to(math.nan, velocity=np.array([0.5])), 0.001)
    assert effort == pytest.approx(1.0 * 0.5)


def test_stop_pushes_nothing_and_no_watchdog_never_trips():
    state = sense(_state(watchdog_timeout=None), 0.0, 0.0)
    state, _ = step(state, _to(1.0), 0.001)
    for _ in range(1000):
        state, effort = step(state, None, 0.001)
    assert not state.watchdog_tripped and effort != 0.0
    _, stopped = step(state, ServoCommand(name=("hinge",), position=np.array([math.nan]), mode=("stop",)), 0.001)
    assert stopped == 0.0


def test_a_fresh_command_rearms_the_watchdog():
    state = sense(_state(watchdog_timeout=0.005), 0.0, 0.0)
    state, _ = step(state, _to(1.0), 0.001)
    for _ in range(10):
        state, effort = step(state, None, 0.001)
    assert state.watchdog_tripped and effort == 0.0
    state, effort = step(state, _to(1.0), 0.001)
    assert not state.watchdog_tripped and effort > 0.0


def test_latch_reads_the_first_joint_and_defaults_the_rest():
    latched = latch(_to(0.2))
    assert (latched.target_rad, latched.velocity_rad_s, latched.feedforward_nm, latched.mode) == (0.2, 0.0, 0.0, "position")


# ---------------------------------------------------------------------------------------------- the shell


def test_configure_refuses_above_the_limits_and_changes_nothing():
    servo = GenericServo("hinge", model=rigid_hinge(), velocity_limit=5.0)
    before = servo.settings()
    for refused in (ServoSettings(max_effort=11.0), ServoSettings(max_velocity=6.0)):
        with pytest.raises(ValueError):
            servo.configure(refused)
    assert servo.settings() == before
    with pytest.raises(TypeError):
        servo.configure({"no_such_setting": 1.0})


def test_a_board_without_a_watchdog_reads_it_as_unsupported():
    servo = GenericServo("hinge", model=rigid_hinge(), watchdog_timeout=None)
    assert servo.settings().watchdog_timeout is None
    with pytest.raises(ValueError, match="does not support"):
        servo.configure({"watchdog_timeout": 0.1})


def test_a_board_period_runs_its_loop_once_per_model_tick():
    model = rigid_hinge()
    servo = GenericServo("hinge", model=model, period_s=0.005)
    servo.command(_to(0.1))
    assert servo.model_ticks == 5 and model.read().header.stamp == pytest.approx(0.005)
    with pytest.raises(ValueError, match="whole number"):
        GenericServo("hinge", model=rigid_hinge(), period_s=0.0015)


def test_reset_returns_the_model_and_the_firmware_to_power_up():
    servo = GenericServo("hinge", model=rigid_hinge())
    for _ in range(100):
        servo.command(_to(0.5))
    servo.configure({"max_effort": 1.0})
    assert servo.run("reset").ok
    assert float(servo.read().position[0]) == 0.0 and servo.settings().max_effort == 4.0
    assert servo.firmware.command is None


def test_ideal_servo_is_still_the_ideal_drive_landing_on_the_target():
    """IdealServo's pinned behaviour through the generic driver: one period's rate-limited step, exactly."""
    from robot_drivers import IdealServo

    servo = IdealServo("hinge")
    servo.command(_to(0.01))
    assert float(servo.read().position[0]) == pytest.approx(0.01, abs=1e-12)
    assert servo.settings().watchdog_timeout is None
