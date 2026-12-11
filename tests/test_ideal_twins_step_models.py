"""The Ideal* twins step through their type's rung code (docs/peps/0009): M0 by default, a higher rung on request.

For each twin: a reading or step through the twin equals the rung's function called directly on the same inputs, bit
for bit; a higher rung (``rung=..., parameters=<that rung's dataclass>``) gives a different, rung-correct result; and
the twin passes its contract's conformance suite at every rung it can be set to.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_msgs.control import GripperCommand, ServoCommand
from robot_msgs.sensor import CameraSettings

from robot_models import IntegratedServo
from robot_models.actuators.servo.joint_models import ServoJoint, step_servo_joint
from robot_models.conveyors.conveyor import models as conveyor_rungs
from robot_models.end_effectors.gripper import models as gripper_rungs
from robot_drivers import CAMERA_HYPERSPECTRAL, CAMERA_RGB, CAMERA_RGBD, CONVEYOR, ENCODER, GRIPPER, SERVO, ConveyorSettings, EncoderSettings, GripperSettings, IdealCamera, IdealConveyor, IdealEncoder, IdealGripper, IdealServo
from robot_drivers.conformance import Case, run_case
from robot_models.joint_model import JointMotion
from robot_models.sensors.camera import models as camera_rungs
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel
from robot_models.sensors.encoder import models as encoder_rungs

SERVO_M2 = IntegratedServo.m2.coulomb_viscous(output_inertia=0.01, gear_ratio=1.0, coulomb_friction=0.1,
                                              viscous_friction=0.03)
SERVO_M1 = IntegratedServo.m1.datasheet(output_inertia=0.02, gear_ratio=1.0)
ENCODER_M1 = encoder_rungs.NoiseLatencyParameters(counts_per_rev=4096, noise_sigma=0.002, latency=0.003)
ENCODER_M2 = encoder_rungs.EccentricityParameters(counts_per_rev=4096, noise_sigma=0.002, latency=0.003,
                                                  eccentricity_harmonics=((1, 0.004, 0.2), (2, 0.001, 0.0)))
TCP = ((0.0, 0.0, 0.15), (0.0, 0.0, 0.3))
GRIPPER_M1 = gripper_rungs.WidthMapParameters(tcp_offset=TCP, finger_width_map={0.0: 0.0, 0.08: 0.07})
GRIPPER_M2 = gripper_rungs.ContactParameters(tcp_offset=TCP, finger_width_map={0.0: 0.0, 0.08: 0.07},
                                             grip_force_map={(0.0, 0.0): 60.0, (0.0, 0.08): 30.0,
                                                             (0.08, 0.0): 0.0, (0.08, 0.08): 0.0},
                                             contact_friction=0.8)
CONVEYOR_M2 = conveyor_rungs.CoulombViscousConveyor(drum_radius=0.05, gear_ratio=10.0, moving_mass=10.0,
                                                    coulomb_friction=2.0, viscous_friction=1.0)
LENS = dict(fx_fy=(60.0, 62.0), cx_cy=(31.5, 23.5), extrinsics=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
CAMERA_M1 = camera_rungs.DistortionParameters(**LENS, distortion=(-0.2, 0.05, 0.001, -0.001, 0.0))
CAMERA_M2 = camera_rungs.ExposureLatencyParameters(**LENS, distortion=(-0.2, 0.05, 0.001, -0.001, 0.0),
                                                   exposure_response=125.0, latency=0.05)


def _scalar(values) -> float:
    return float(np.asarray(values, dtype=float)[0])


def _assert_conformant(case: Case) -> None:
    failures = [outcome for outcome in run_case(case) if outcome.result == "fail"]
    assert not failures, [(outcome.check, outcome.detail) for outcome in failures]


# --- servo: actuators/servo/joint_models.py --------------------------------------------------------------------------


def _servo_ticks(servo: IdealServo, targets) -> list[tuple[JointMotion, float, JointMotion]]:
    """(motion before, torque the twin applied, motion after) for each command."""
    ticks = []
    for target in targets:
        before = servo.read()
        servo.command(ServoCommand(name=(servo.name,), position=np.array([target]), velocity=np.zeros(1)))
        after = servo.read()
        ticks.append((JointMotion(_scalar(before.position), _scalar(before.velocity)), _scalar(after.effort),
                      JointMotion(_scalar(after.position), _scalar(after.velocity))))
    return ticks


@pytest.mark.parametrize("rung, parameters", [("M0.ideal", None), ("M1.datasheet", SERVO_M1),
                                              ("M2.coulomb_viscous", SERVO_M2)])
def test_servo_steps_are_the_rung_step(rung, parameters):
    servo = IdealServo("hinge", rung=rung, parameters=parameters)
    assert isinstance(servo.joint, ServoJoint) and servo.joint.rung == rung == servo.rung
    for before, torque, after in _servo_ticks(servo, [0.0, 0.05, 0.3, 0.3, -0.2] + [0.1] * 30):
        expected, _state = step_servo_joint(servo.joint, before, torque, servo.period_s, {})
        assert (after.position_rad, after.velocity_rad_s) == (expected.position_rad, expected.velocity_rad_s)


def test_servo_m2_friction_lags_the_ideal_servo():
    ideal = [after for _, _, after in _servo_ticks(IdealServo("hinge"), [0.3] * 5)]
    lossy = [after for _, _, after in _servo_ticks(IdealServo("hinge", parameters=SERVO_M2), [0.3] * 5)]
    assert all(m2.position_rad < m0.position_rad for m0, m2 in zip(ideal, lossy))
    # rung-correct: from rest the joint breaks away against the Coulomb level only (friction is read at the old speed,
    # 0: step_servo_joint is semi-implicit), so tick one loses exactly coulomb_friction * dt / inertia of speed
    dt, inertia = 0.01, 0.01
    assert math.isclose(ideal[0].velocity_rad_s - lossy[0].velocity_rad_s, 0.1 * dt / inertia, rel_tol=1e-9)


def test_servo_rung_and_parameters_must_agree():
    with pytest.raises(ValueError, match="parameters"):
        IdealServo("hinge", rung="M2.coulomb_viscous")
    with pytest.raises(ValueError, match="M1.datasheet"):
        IdealServo("hinge", rung="M1.datasheet", parameters=SERVO_M2)


@pytest.mark.parametrize("parameters", [None, SERVO_M1, SERVO_M2], ids=["M0", "M1", "M2"])
def test_servo_conforms_at_every_rung(parameters):
    _assert_conformant(Case("ideal servo", SERVO, lambda: IdealServo("hinge", parameters=parameters)))


# --- encoder: sensors/encoder/models.py ------------------------------------------------------------------------------


def _shaft(time_s):
    return 0.3 + 2.0 * time_s + 0.1 * np.sin(7.0 * time_s)


def _encoder_readings(encoder: IdealEncoder, count: int = 50) -> tuple[np.ndarray, np.ndarray]:
    reads = [encoder.read() for _ in range(count)]
    return np.array([float(r.header.stamp) for r in reads]), np.array([_scalar(r.position) for r in reads])


def test_encoder_m0_reading_is_the_quantiser():
    encoder = IdealEncoder("shaft", angle_rad=_shaft, counts_per_rev=4096)
    stamps, positions = _encoder_readings(encoder)
    expected = encoder_rungs.quantise(encoder_rungs.QuantiserParameters(4096), _shaft(stamps))
    assert np.array_equal(positions, expected)
    assert encoder.rung == "M0.quantiser"


@pytest.mark.parametrize("parameters, rung_function", [(ENCODER_M1, encoder_rungs.read_noise_latency),
                                                       (ENCODER_M2, encoder_rungs.read_eccentricity)])
def test_encoder_higher_rung_reading_is_the_rung_function_with_the_seed(parameters, rung_function):
    encoder = IdealEncoder("shaft", angle_rad=_shaft, parameters=parameters, seed=7)
    stamps, positions = _encoder_readings(encoder)
    random = np.random.default_rng(7)
    expected = np.concatenate([rung_function(parameters, _shaft, np.array([t]), random) for t in stamps])
    assert np.array_equal(positions, expected)
    # different from M0: noise and latency move the reading off the plain quantiser
    quantised = encoder_rungs.quantise(parameters, _shaft(stamps))
    assert not np.array_equal(positions, quantised)
    # reproducible by seed, and reset re-seeds
    encoder.run("reset")
    assert np.array_equal(_encoder_readings(encoder)[1], positions)
    other = IdealEncoder("shaft", angle_rad=_shaft, parameters=parameters, seed=8)
    assert not np.array_equal(_encoder_readings(other)[1], positions)


def test_encoder_rung_names_its_parameters():
    with pytest.raises(ValueError, match="parameters"):
        IdealEncoder("shaft", rung="M1.noise_latency")
    with pytest.raises(ValueError, match="M2.eccentricity"):
        IdealEncoder("shaft", rung="M2.eccentricity", parameters=ENCODER_M1)


@pytest.mark.parametrize("parameters", [None, ENCODER_M1, ENCODER_M2], ids=["M0", "M1", "M2"])
def test_encoder_conforms_at_every_rung(parameters):
    _assert_conformant(Case("ideal encoder", ENCODER, lambda: IdealEncoder("shaft", parameters=parameters),
                            refused=EncoderSettings(filter_bandwidth=1e6)))


# --- gripper: end_effectors/gripper/models.py ------------------------------------------------------------------------


def _settle(gripper: IdealGripper, width: float, max_effort: float = 1000.0):
    for _ in range(300):
        gripper.command(GripperCommand(width=width, max_effort=max_effort))
    return gripper.read()


@pytest.mark.parametrize("parameters", [None, gripper_rungs.TcpParameters(TCP), GRIPPER_M1, GRIPPER_M2],
                         ids=["M0 default", "M0", "M1", "M2"])
def test_gripper_tool_pose_is_m0_tcp(parameters):
    gripper = IdealGripper("claw", parameters=parameters)
    flange = np.eye(4)
    flange[:3, 3] = (0.4, -0.1, 0.3)
    expected = gripper_rungs.tool_pose(gripper.parameters, flange)
    assert np.array_equal(gripper.tool_pose(flange), expected)
    if parameters is None:
        assert gripper.parameters == gripper_rungs.TcpParameters(((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))


def test_gripper_m0_opens_to_the_commanded_width_m1_to_the_width_map():
    assert _scalar(_settle(IdealGripper("claw"), 0.04).position) == 0.04
    mapped = _settle(IdealGripper("claw", rung="M1.width_map", parameters=GRIPPER_M1), 0.04)
    assert _scalar(mapped.position) == gripper_rungs.finger_width(GRIPPER_M1, 0.04) == 0.035


def test_gripper_m2_grip_force_is_the_contact_map():
    gripper = IdealGripper("claw", item_width=0.03, parameters=GRIPPER_M2, max_effort=100.0)
    state = _settle(gripper, 0.0)
    width = _scalar(state.position)
    assert width == 0.03
    assert _scalar(state.effort) == gripper_rungs.pad_force(GRIPPER_M2, 0.0, width=width)  # 60 - 30 * 0.03/0.08
    m0 = _settle(IdealGripper("claw", item_width=0.03, max_effort=100.0), 0.0)
    assert _scalar(m0.effort) == 100.0 != _scalar(state.effort)


@pytest.mark.parametrize("parameters", [None, GRIPPER_M1, GRIPPER_M2], ids=["M0", "M1", "M2"])
def test_gripper_conforms_at_every_rung(parameters):
    _assert_conformant(Case("ideal gripper", GRIPPER, lambda: IdealGripper("claw", parameters=parameters),
                            refused=GripperSettings(max_effort=1e6)))


# --- conveyor: conveyors/conveyor/models.py --------------------------------------------------------------------------


def _belt_ticks(conveyor: IdealConveyor, speeds):
    ticks = []
    for speed in speeds:
        before = conveyor.read()
        conveyor.command(ServoCommand(name=(conveyor.name,), position=np.array([math.nan]), velocity=np.array([speed])))
        after = conveyor.read()
        ticks.append((conveyor_rungs.BeltState(_scalar(before.position), _scalar(before.velocity)),
                      conveyor.drive_force_n,
                      conveyor_rungs.BeltState(_scalar(after.position), _scalar(after.velocity))))
    return ticks


@pytest.mark.parametrize("parameters", [None, CONVEYOR_M2], ids=["M0", "M2"])
def test_conveyor_steps_are_the_rung_step(parameters):
    conveyor = IdealConveyor("belt", parameters=parameters)
    assert conveyor.rung == ("M0.ideal" if parameters is None else "M2.coulomb_viscous")
    for before, force, after in _belt_ticks(conveyor, [0.1] * 20 + [-0.05] * 20 + [0.0] * 5):
        assert after == conveyor_rungs.step_conveyor(conveyor.parameters, before, force, conveyor.period_s)


def test_conveyor_m2_friction_lags_the_ideal_belt():
    ideal = _belt_ticks(IdealConveyor("belt"), [0.1] * 30)[-1][2]
    lossy = _belt_ticks(IdealConveyor("belt", rung="M2.coulomb_viscous", parameters=CONVEYOR_M2), [0.1] * 30)[-1][2]
    # rung-correct: at speed the belt lags by the friction over one tick, (Fc + b v) dt / m
    assert math.isclose(ideal.velocity_m_s - lossy.velocity_m_s, (2.0 + 1.0 * lossy.velocity_m_s) * 0.01 / 10.0,
                        rel_tol=1e-6)


@pytest.mark.parametrize("parameters", [None, CONVEYOR_M2], ids=["M0", "M2"])
def test_conveyor_conforms_at_every_rung(parameters):
    _assert_conformant(Case("ideal conveyor", CONVEYOR, lambda: IdealConveyor("belt", parameters=parameters),
                            refused=ConveyorSettings(max_speed=100.0)))


# --- camera: sensors/camera/models.py over sensors/camera_model.py ---------------------------------------------------


def _points():
    random = np.random.default_rng(0)
    depth = random.uniform(0.5, 3.0, (40, 1))
    return np.hstack([random.uniform(-0.3, 0.3, (40, 2)) * depth, depth])


def test_camera_m0_lens_is_the_pinhole_rung():
    camera = IdealCamera("front", "rgb")
    assert camera.rung == "M0.pinhole"
    pinhole = camera_rungs.PinholeParameters(fx_fy=(64.0, 64.0), cx_cy=(32.0, 24.0),
                                             extrinsics=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
    assert camera.parameters == pinhole
    assert np.array_equal(camera.pixels(_points()), camera_rungs.pinhole_pixels(pinhole, _points()))
    rendered = PinholeCameraModel.ideal(64, 48).render(IdealScene(depth_m=0.5), CameraSettings(exposure_time=0.004, gain=0.0))
    level = rendered.pixels[..., 0]
    assert np.array_equal(camera.read().data[..., 0], np.round(level * 255).astype(np.uint8))


@pytest.mark.parametrize("parameters, rung_pixels", [(CAMERA_M1, camera_rungs.distortion_pixels),
                                                     (CAMERA_M2, lambda p, x: camera_rungs.exposure_latency_frame(
                                                         p, x, camera_rungs.Exposure(1.0, 0.004, 0.0)).pixels)])
def test_camera_higher_rung_lens_and_frame(parameters, rung_pixels):
    camera = IdealCamera("front", "rgbd", parameters=parameters)
    assert np.array_equal(camera.pixels(_points()), rung_pixels(parameters, _points()))
    lens = PinholeCameraModel(width=64, height=48, fx=60.0, fy=62.0, cx=31.5, cy=23.5, distortion=parameters.distortion,
                              **({"exposure_response": parameters.exposure_response}
                                 if isinstance(parameters, camera_rungs.ExposureLatencyParameters) else {}))
    rendered = lens.render(IdealScene(depth_m=0.5), CameraSettings(exposure_time=0.004, gain=0.0))
    frame = camera.read()
    assert np.array_equal(frame.color.data[..., 0], np.round(rendered.pixels[..., 0] * 255).astype(np.uint8))
    assert np.array_equal(frame.depth.data, rendered.depth_m.astype(np.float32))
    m0 = IdealCamera("front", "rgbd").read()
    assert not np.array_equal(frame.color.data, m0.color.data)
    latency = getattr(parameters, "latency", 0.0)
    assert float(frame.header.stamp) == 1.0 / 30.0 + latency
    info = camera.camera_info()
    assert np.array_equal(np.asarray(info.k, dtype=float).reshape(3, 3)[[0, 1, 0, 1], [0, 1, 2, 2]],
                          [60.0, 62.0, 31.5, 23.5])


def test_camera_m2_exposure_response_scales_the_grey_level():
    half = IdealCamera("front", "hyperspectral", parameters=CAMERA_M2).read().data.astype(float)
    full = IdealCamera("front", "hyperspectral", parameters=camera_rungs.ExposureLatencyParameters(
        **LENS, distortion=CAMERA_M2.distortion, exposure_response=250.0, latency=0.05)).read().data.astype(float)
    assert np.allclose(half, np.round(full / 2.0), atol=1.0) and half.max() < full.max()


@pytest.mark.parametrize("parameters", [None, CAMERA_M1, CAMERA_M2], ids=["M0", "M1", "M2"])
@pytest.mark.parametrize("kind, contract", [("rgb", CAMERA_RGB), ("rgbd", CAMERA_RGBD),
                                            ("hyperspectral", CAMERA_HYPERSPECTRAL)])
def test_camera_conforms_at_every_rung(kind, contract, parameters):
    _assert_conformant(Case(f"ideal {kind} camera", contract, lambda: IdealCamera("front", kind, parameters=parameters)))
