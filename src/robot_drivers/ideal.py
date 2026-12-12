"""The stock generic driver of every part type: pure numpy, no device, no simulator, passes every test.

    from robot_drivers import GenericRgbdCameraDriver, GenericServoDriver
    servo = GenericServoDriver("hinge")            # rate-limited perfect tracking
    camera = GenericRgbdCameraDriver("front")      # a deterministic test pattern and a flat depth plane

What they are for: the reference every conformance row is read against, a stand-in part for a wrapper (a like_keras
component lane) or a skill test, and proof that each protocol can be met in a few dozen lines. By default each runs its
type's ladder rung M0 (ideal) with time added: an actuator advances one `period_s` per `command()`, a sensor per
`read()`. `GenericServoDriver` and the cameras are the generic firmware (generic.py, docs/peps/0012) over their M0
models, pushing on the model through the inner contract (JOINT_MODEL, CAMERA_MODEL); `GenericServoDriver(model=...)`
swaps the physics for any model the FOC driver's slot takes.

WHY "Generic...Driver", not "Ideal..." (docs/peps/0008, Zach 2026-12-11): "Ideal" named the physics model, not the
driver; the physics is an argument (a rung's `parameters`, or the servo's `model=`). The `Ideal*` names still import,
with a DeprecationWarning.

Each one steps through its type's rung code (docs/peps/0009): M0 by default, a higher rung when given that rung's
parameters (the rung's own dataclass or Model), so the twin reads exactly what the rung function computes:

    from robot_models import IntegratedServo
    from robot_drivers import GenericEncoderDriver, GenericServoDriver
    from robot_models.sensors.encoder.models import NoiseLatencyParameters
    lossy = GenericServoDriver("hinge", rung="M2.coulomb_viscous", parameters=IntegratedServo.m2.coulomb_viscous(
        output_inertia=0.01, gear_ratio=1.0, coulomb_friction=0.1, viscous_friction=0.03))
    noisy = GenericEncoderDriver("shaft", parameters=NoiseLatencyParameters(counts_per_rev=4096, noise_sigma=0.002,
                                                                            latency=0.003), seed=7)

`rung` is optional when `parameters` are given (they name their rung); a rung above M0 without its parameters, or a
rung that disagrees with them, raises ValueError.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np
from robot_msgs.control import GripperCommand, ServoCommand, SwitchCommand, SwitchSettings, SwitchState
from robot_msgs.geometry import Pose
from robot_msgs.sensor import Image, JointState
from robot_msgs.std import Header

from robot_models.actuators.servo.joint_models import STEPPABLE, ServoJoint, joint_model_of
from robot_models.conveyors.conveyor import models as _conveyor_rungs
from robot_models.end_effectors.gripper import models as _gripper_rungs
from robot_drivers import compute as _compute
from robot_drivers import conveyor as _conveyor
from robot_drivers import encoder as _encoder
from robot_drivers import gripper as _gripper
from robot_drivers import switch as _switch
from robot_models.interfaces.base import ActuatorBase, PartBase
from robot_drivers.camera import CAMERA_FRAMES, RgbdFrame, SpectralFrame
from robot_models.interfaces.camera_model import camera_model_part
from robot_drivers.compute import ClockState, ComputerSettings, ComputerState, ReaderSettings
from robot_drivers.computer_parts import (
    CpuSettings,
    CpuState,
    DiskSettings,
    DiskState,
    FanSettings,
    FanState,
    GpuSettings,
    GpuState,
    MemorySettings,
    MemoryState,
    NetworkInterfaceSettings,
    NetworkInterfaceState,
)
from robot_drivers.conveyor import ConveyorSettings
from robot_drivers.encoder import EncoderSettings
from robot_drivers._renames import renamed
from robot_drivers.driver_type import UtilityCalls
from robot_drivers.generic import GenericCamera, GenericFOCDriver, IdealLoop
from robot_drivers.gripper import GripperSettings
from robot_models.interfaces.joint_model import joint_model_part
from robot_models.interfaces.signatures import SteppedSwitch
from robot_models.sensors.camera import models as _camera_rungs
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel
from robot_models.sensors.encoder import models as _encoder_rungs


def _within(owner: str, name: str, value: float, high: float) -> None:
    if value > high:
        raise ValueError(f"{owner}: {name}={value} is above its limit {high}")


def _mode(command: ServoCommand) -> str:
    return command.mode[0] if command.mode is not None else "position"


def _rung_of(owner: str, rung: str | None, parameters: Any, named: str | None, bottom: str) -> str:
    """The rung a twin runs: the one its `parameters` name (`named`), checked against an asked `rung`; M0 (`bottom`)
    when neither is given. WHY refuse a bare higher rung: its parameters have no honest default (a made-up friction or
    noise would read as measured), so the caller states them."""
    if parameters is None:
        if rung not in (None, bottom):
            raise ValueError(f"{owner}: rung {rung!r} needs its parameters (that rung's dataclass); only {bottom} has defaults")
        return bottom
    if named is None:
        raise ValueError(f"{owner}: {type(parameters).__name__} is not the parameters of a rung this twin steps")
    if rung is not None and rung != named:
        raise ValueError(f"{owner}: rung {rung!r} was asked but the parameters are {named}'s")
    return named


def _first(values: Any, default: float = math.nan) -> float:
    return default if values is None else float(np.asarray(values, dtype=float)[0])


class GenericServoDriver(GenericFOCDriver):
    """Perfect tracking at most `max_velocity` per period: the generic driver (interfaces/generic.py) with the ideal
    drive's loop (`IdealLoop`) over the servo ladder's joint (actuators/servo/joint_models.py) behind JOINT_MODEL. Each
    `command()` the ideal drive applies the torque that puts the rung's inertia on the rate-limited target velocity in
    one period, and the rung's `step_servo_joint` moves the joint. At M0.ideal (the default, `output_inertia`
    0.01 kg.m^2) nothing resists, so the joint lands on the target; at a higher rung (`parameters` an
    `IntegratedServo.mN.<rung>(...)` Model) the rung's friction takes its share. Effort reads that applied torque (N.m).
    `max_effort` is kept (an ideal drive never needs it) and capped at `effort_limit`; it has no watchdog.

    `model=` swaps the physics: anything the FOC driver's slot takes (`robot_drivers.foc.model_slot`: a JOINT_MODEL
    part, a rung's `.joint_model()`, a stepped or free-running model). The ideal drive's loop needs the joint's
    inertia, which an arbitrary model does not state, so with `model=` the firmware runs `loop` (default: the generic
    driver's textbook `PdLoop`) at the model's own tick unless `period_s` is given; `rung` / `parameters` /
    `initial_rad` then do not apply (the model is where the joint starts).

    WHY the generic driver (Zach, 2026-12-10, docs/peps/0012): one stock driver per type, not an ideal part beside it;
    the ideal servo is that driver's firmware at its ideal loop, over the M0 model. WHY a subclass of GenericFOCDriver
    and not a second firmware (docs/peps/0008, the one open call of the 2026-12-11 proposal): GenericServoDriver is the
    public stock name, GenericFOCDriver stays the FOC driver it is, and this is that driver with the ideal M0 model
    plugged in by default."""

    def __init__(self, name: str, *, model: Any = None, initial_rad: float = 0.0, period_s: float | None = None,
                 max_effort: float = 4.0, max_velocity: float = 2.0, effort_limit: float = 10.0, rung: str | None = None,
                 parameters: Any = None, loop: Any = None) -> None:
        if model is not None:
            if rung is not None or parameters is not None or initial_rad != 0.0:
                raise ValueError(f"{name}: model= is the physics; rung, parameters and initial_rad describe the default "
                                 "ideal model and cannot be given with it")
            self.rung, self.parameters, self.joint, self._q0 = None, None, None, None
            super().__init__(name, model=model, period_s=period_s, loop=loop, max_effort=max_effort,
                             max_velocity=max_velocity, watchdog_timeout=None, effort_limit=effort_limit)
            return
        period_s = 0.01 if period_s is None else period_s
        named = getattr(parameters, "key", None) if parameters is not None else None
        self.rung = _rung_of(name, rung, parameters, named if named in STEPPABLE else None, "M0.ideal")
        if parameters is None:
            from robot_models import IntegratedServo  # noqa: PLC0415  WHY lazy: model families load on first use

            parameters = IntegratedServo.m0.ideal(output_inertia=0.01, gear_ratio=1.0)
        self.parameters = parameters
        joint_model = joint_model_of(parameters)
        self.joint: ServoJoint = joint_model.joint
        self._q0 = float(initial_rad)
        joint_model.position_rad = self._q0  # WHY before wrapping: the inner part's reset returns to where it was built
        # WHY the M0 inverse dynamics and no friction feed-forward: the ideal drive knows only the inertia, so a higher
        # rung's friction shows in the motion instead of being cancelled (the rung is what differs, not the drive).
        super().__init__(name, model=joint_model_part(joint_model, name=name, period_s=period_s), period_s=period_s,
                         loop=loop if loop is not None else IdealLoop(self.joint.inertia_kg_m2),
                         max_effort=max_effort, max_velocity=max_velocity,
                         watchdog_timeout=None, effort_limit=effort_limit)


_CAMERA_RUNGS = {_camera_rungs.PinholeParameters: "M0.pinhole", _camera_rungs.DistortionParameters: "M1.distortion",
                 _camera_rungs.ExposureLatencyParameters: "M2.exposure_latency"}


class GenericCameraDriver(GenericCamera):
    """A pinhole camera of any `kind` ("rgb", "rgbd", "hyperspectral") looking at a fixed test pattern: brightness scales
    with exposure_time x 10^(gain/20); depth is a flat plane at `depth_m`; a hyperspectral cube has `bands` bands.

    Its lens is the camera ladder's (sensors/camera/models.py): M0.pinhole by default (fx = fy = width, the principal
    point at the centre, at the card's home pose); `parameters` a `DistortionParameters` (M1) adds Brown-Conrady
    distortion, an `ExposureLatencyParameters` (M2) also the sensor's `exposure_response` and the frame's `latency`
    (each stamp is the exposure's time plus it). The rung's `extrinsics` are where the camera looks at the card from.

    It is the generic driver (interfaces/generic.py, docs/peps/0012) over the camera model behind CAMERA_MODEL: `model`
    is that inner part, `lens` its `PinholeCameraModel`, `scene` the `IdealScene`; this class adds only the test card's
    colour mapping and the made-up spectral response."""

    KINDS = tuple(CAMERA_FRAMES)

    def __init__(self, name: str, kind: str, *, width: int = 64, height: int = 48, bands: int = 8,
                 frame_rate: float = 30.0, exposure_time: float = 0.004, gain: float = 0.0, depth_m: float = 0.5,
                 max_exposure_time: float = 0.1, max_gain: float = 24.0, rung: str | None = None,
                 parameters: Any = None) -> None:
        if kind not in CAMERA_FRAMES:
            raise ValueError(f"camera kind {kind!r} is not one of {sorted(CAMERA_FRAMES)}")
        self.width, self.height, self.bands = int(width), int(height), int(bands)
        self.depth_m = float(depth_m)
        self.rung = _rung_of(name, rung, parameters, _CAMERA_RUNGS.get(type(parameters)), "M0.pinhole")
        # WHY the camera model + scene (docs/peps/0008): the ideal camera is the pinhole model rendering the test card,
        # the same physics a camera's firmware twin renders through; this part only adds time and the colour mapping.
        lens = PinholeCameraModel.ideal(self.width, self.height)
        latency_s, pose = 0.0, None
        if parameters is None:
            parameters = _camera_rungs.PinholeParameters(fx_fy=(lens.fx, lens.fy), cx_cy=(lens.cx, lens.cy),
                                                         extrinsics=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
        else:
            (fx, fy), (cx, cy) = parameters.fx_fy, parameters.cx_cy
            response = getattr(parameters, "exposure_response", lens.exposure_response)
            lens = PinholeCameraModel(width=self.width, height=self.height, fx=fx, fy=fy, cx=cx, cy=cy,
                                      distortion=getattr(parameters, "distortion", _camera_rungs.NO_DISTORTION),
                                      exposure_response=response)
            latency_s = float(getattr(parameters, "latency", 0.0))
            pose = _optical_pose(parameters.extrinsics)
        self.parameters, self.lens = parameters, lens
        self.scene = IdealScene(depth_m=self.depth_m)
        super().__init__(name, model=camera_model_part(lens, self.scene, name=name, frame_rate_hz=frame_rate), kind=kind,
                         frame_rate=frame_rate, exposure_time=exposure_time, gain=gain,
                         max_exposure_time=max_exposure_time, max_gain=max_gain, latency_s=latency_s, pose=pose)

    def pixels(self, points_world: np.ndarray) -> np.ndarray:
        """Where world points (N, 3) land on this camera's sensor (N, 2): the rung's own projection function."""
        if isinstance(self.parameters, _camera_rungs.DistortionParameters | _camera_rungs.ExposureLatencyParameters):
            return _camera_rungs.distortion_pixels(self.parameters, points_world)  # M2's pixels are M1's
        return _camera_rungs.pinhole_pixels(self.parameters, points_world)

    def _develop(self, physical: RgbdFrame, header: Header) -> Any:
        """The test card's mapping of the grey level: (level, flipped level, 1 - level) as rgb8, or a spectral cube."""
        level = np.asarray(physical.color.data, dtype=float)[..., 0]
        if self.kind == "hyperspectral":
            response = np.linspace(0.5, 1.0, self.bands)
            cube = np.round(level[..., None] * response * 4095).astype(np.uint16)
            return SpectralFrame(data=cube, wavelengths=np.linspace(400e-9, 1000e-9, self.bands), header=header)
        rgb = np.round(np.stack([level, level[::-1], 1.0 - level], axis=-1) * 255).astype(np.uint8)
        color = Image(data=rgb, encoding="rgb8", header=header)
        if self.kind == "rgb":
            return color
        depth = Image(data=np.asarray(physical.depth.data, dtype=np.float32), encoding="32FC1", header=header)
        return RgbdFrame(color=color, depth=depth, header=header)

    def _identify(self) -> dict[str, Any]:
        frame = self.read()
        return {"kind": self.kind, "stamp": float(frame.header.stamp), "width": self.width, "height": self.height}


class GenericRgbCameraDriver(GenericCameraDriver):
    """The stock `RgbCameraDriver`: `GenericCameraDriver` of kind "rgb" (the same keywords)."""

    def __init__(self, name: str, **options: Any) -> None:
        super().__init__(name, "rgb", **options)


class GenericRgbdCameraDriver(GenericCameraDriver):
    """The stock `RgbdCameraDriver`: `GenericCameraDriver` of kind "rgbd" (the same keywords)."""

    def __init__(self, name: str, **options: Any) -> None:
        super().__init__(name, "rgbd", **options)


class GenericHyperspectralCameraDriver(GenericCameraDriver):
    """The stock `HyperspectralCameraDriver`: `GenericCameraDriver` of kind "hyperspectral" (the same keywords)."""

    def __init__(self, name: str, **options: Any) -> None:
        super().__init__(name, "hyperspectral", **options)


def _optical_pose(extrinsics: Any) -> Pose | None:
    """A rung's ((x, y, z), (roll, pitch, yaw)) as the optical frame's pose in the card's world; None at the home pose.

    WHY None at home: the card's home view is its byte-pinned path (camera_model.IdealScene), so an M1/M2 camera at the
    default extrinsics renders exactly as M0 does, through the same code."""
    translation, (roll, pitch, yaw) = extrinsics
    if not any(translation) and not any((roll, pitch, yaw)):
        return None
    matrix = np.eye(4)
    matrix[:3, :3] = _camera_rungs.rotation_from_rpy(roll, pitch, yaw)
    matrix[:3, 3] = translation
    return Pose.from_matrix(matrix)


_GRIPPER_RUNGS = {_gripper_rungs.TcpParameters: "M0.tcp", _gripper_rungs.WidthMapParameters: "M1.width_map",
                  _gripper_rungs.ContactParameters: "M2.contact"}


class GenericGripperDriver(UtilityCalls, ActuatorBase):
    """Parallel jaws from `open_width` (m) shut to 0 at `speed`; an item of `item_width` stops them there and the grip
    force is then the smaller of the command's and the setting's max_effort (N).

    The gripper ladder's rungs (end_effectors/gripper/models.py): M0.tcp (the default, a zero `tcp_offset`) gives
    `tool_pose`; `parameters` a `WidthMapParameters` (M1) sends the jaws to `finger_width(command width)` instead of the
    commanded width; a `ContactParameters` (M2) also grips with `pad_force(command width, width)`, still capped by the
    command's and the setting's max_effort."""

    settings_type = GripperSettings
    command_type = GripperCommand
    UTILITIES = _gripper.UTILITIES

    def __init__(self, name: str, *, open_width: float = 0.08, item_width: float | None = None, period_s: float = 0.01,
                 speed: float = 0.05, max_effort: float = 40.0, limit_n: float = 100.0, rung: str | None = None,
                 parameters: Any = None) -> None:
        super().__init__(name)
        self.open_width, self.item_width, self.period_s, self.limit_n = float(open_width), item_width, float(period_s), limit_n
        self.rung = _rung_of(name, rung, parameters, _GRIPPER_RUNGS.get(type(parameters)), "M0.tcp")
        self.parameters = parameters if parameters is not None else _gripper_rungs.TcpParameters(
            tcp_offset=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
        self._width, self._force, self._t = self.open_width, 0.0, 0.0
        self._stored = {"max_effort": float(max_effort), "speed": float(speed)}
        self._live = dict(self._stored)

    def tool_pose(self, flange_pose: np.ndarray) -> np.ndarray:
        """M0.tcp at every rung: the tool centre point's 4 x 4 pose for a flange pose (each rung extends M0's)."""
        return _gripper_rungs.tool_pose(self.parameters, flange_pose)

    def _read(self) -> JointState:
        return JointState(name=(self.name,), position=np.array([self._width]), velocity=np.zeros(1),
                          effort=np.array([self._force]), header=Header(stamp=self._t))

    def _command(self, command: GripperCommand) -> None:
        asked = min(max(command.width, 0.0), self.open_width)
        mapped = isinstance(self.parameters, _gripper_rungs.WidthMapParameters)
        # WHY the map reads the width command (m) as its command: the contract's command is a width, and M1 is the
        # opening the fingers actually reach for it (ladder M1.width_map: "width = finger_width_map(command)")
        target = min(max(_gripper_rungs.finger_width(self.parameters, asked), 0.0), self.open_width) if mapped else asked
        floor = self.item_width if self.item_width is not None and target < self.item_width else target
        step = self._live["speed"] * self.period_s
        self._width = float(np.clip(floor, self._width - step, self._width + step))
        squeezing = self.item_width is not None and target < self.item_width and self._width <= self.item_width
        cap = min(command.max_effort, self._live["max_effort"])
        if squeezing and isinstance(self.parameters, _gripper_rungs.ContactParameters):
            self._force = min(_gripper_rungs.pad_force(self.parameters, asked, width=self._width), cap)
        else:
            self._force = cap if squeezing else 0.0
        self._t += self.period_s

    def _settings(self) -> GripperSettings:
        return GripperSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "max_effort" in changes:
            _within(self.name, "max_effort", changes["max_effort"], self.limit_n)
        self._live.update(changes)

    def _reset(self) -> None:
        self._width, self._force, self._t = self.open_width, 0.0, 0.0
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        start = self._width
        twitch = max(0.0, start - 0.005) if start >= 0.005 else start + 0.005
        for target in (twitch, start):
            for _ in range(int(round(0.5 / self.period_s))):
                self.command(GripperCommand(width=target, max_effort=1.0))
        return {"start_m": start, "twitch_m": twitch, "end_m": self._width}


_CONVEYOR_RUNGS = {_conveyor_rungs.IdealConveyor: "M0.ideal", _conveyor_rungs.CoulombViscousConveyor: "M2.coulomb_viscous"}


class GenericConveyorDriver(UtilityCalls, ActuatorBase):
    """A belt whose speed follows the command at `acceleration`, never above `max_speed` (m/s); travel integrates.

    Stepped through the conveyor ladder (conveyors/conveyor/models.py `step_conveyor`): each `command()` the ideal drive
    applies the force that puts the rung's moving mass on the acceleration-limited speed in one period. M0.ideal by
    default (20 kg on a 50 mm drum, 10:1); `parameters` a `CoulombViscousConveyor` (M2) adds its belt friction, which the
    drive does not cancel. `drive_force_n` is the last force applied (N)."""

    settings_type = ConveyorSettings
    command_type = ServoCommand
    UTILITIES = _conveyor.UTILITIES

    def __init__(self, name: str, *, period_s: float = 0.01, max_speed: float = 0.5, acceleration: float = 1.0,
                 speed_limit: float = 2.0, rung: str | None = None, parameters: Any = None) -> None:
        super().__init__(name)
        self.period_s, self.speed_limit = float(period_s), float(speed_limit)
        self.rung = _rung_of(name, rung, parameters, _CONVEYOR_RUNGS.get(type(parameters)), "M0.ideal")
        self.parameters = parameters if parameters is not None else _conveyor_rungs.IdealConveyor(
            drum_radius=0.05, gear_ratio=10.0, moving_mass=20.0)
        self._belt, self._t, self.drive_force_n = _conveyor_rungs.BeltState(), 0.0, 0.0
        self._stored = {"max_speed": float(max_speed), "acceleration": float(acceleration)}
        self._live = dict(self._stored)

    def _read(self) -> JointState:
        return JointState(name=(self.name,), position=np.array([self._belt.position_m]),
                          velocity=np.array([self._belt.velocity_m_s]), header=Header(stamp=self._t))

    def _command(self, command: ServoCommand) -> None:
        cap = self._live["max_speed"]
        goal = 0.0 if _mode(command) != "position" else float(np.clip(_first(command.velocity, 0.0), -cap, cap))
        dv = self._live["acceleration"] * self.period_s
        speed = self._belt.velocity_m_s
        wanted = float(np.clip(goal, speed - dv, speed + dv))
        # WHY M0's inverse dynamics only: a higher rung's friction shows in the belt, not cancelled by the drive
        self.drive_force_n = self.parameters.moving_mass * (wanted - speed) / self.period_s
        self._belt = _conveyor_rungs.step_conveyor(self.parameters, self._belt, self.drive_force_n, self.period_s)
        self._t += self.period_s

    def _settings(self) -> ConveyorSettings:
        return ConveyorSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "max_speed" in changes:
            _within(self.name, "max_speed", changes["max_speed"], self.speed_limit)
        self._live.update(changes)

    def _reset(self) -> None:
        self._belt, self.drive_force_n = _conveyor_rungs.BeltState(self._belt.position_m, 0.0), 0.0  # travel is kept
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        start = self._belt.position_m
        jog = ServoCommand(name=(self.name,), position=np.array([math.nan]), velocity=np.array([0.02]))
        for _ in range(int(round(1.0 / self.period_s))):
            self.command(jog)
        stop = ServoCommand(name=(self.name,), position=np.array([math.nan]), mode=("stop",))
        for _ in range(int(round(0.5 / self.period_s))):
            self.command(stop)
        return {"travel_m": round(self._belt.position_m - start, 6)}


_ENCODER_RUNGS = {_encoder_rungs.QuantiserParameters: "M0.quantiser", _encoder_rungs.NoiseLatencyParameters: "M1.noise_latency",
                  _encoder_rungs.EccentricityParameters: "M2.eccentricity"}


class GenericEncoderDriver(UtilityCalls, PartBase):
    """A shaft at `angle_rad` (a constant, or a function of time s), quantised to `counts_per_rev`; the reading is the
    quantised angle minus zero_offset, its velocity a first-order low-pass at filter_bandwidth.

    The reported angle is the encoder ladder's (sensors/encoder/models.py): M0.quantiser by default; `parameters` a
    `NoiseLatencyParameters` (M1) or `EccentricityParameters` (M2) reads through that rung's function, its noise drawn
    from a generator seeded with `seed` (reset re-seeds, so a run repeats). Their `counts_per_rev` replaces the keyword."""

    settings_type = EncoderSettings
    UTILITIES = _encoder.UTILITIES

    def __init__(self, name: str, *, angle_rad: float | Callable[[float], float] = 0.3, counts_per_rev: int = 2**14,
                 period_s: float = 0.001, zero_offset: float = 0.0, filter_bandwidth: float = 100.0,
                 rung: str | None = None, parameters: Any = None, seed: int = 0) -> None:
        super().__init__(name)
        self._angle = angle_rad if callable(angle_rad) else (lambda _t, a=float(angle_rad): a)
        self.rung = _rung_of(name, rung, parameters, _ENCODER_RUNGS.get(type(parameters)), "M0.quantiser")
        self.parameters = parameters if parameters is not None else _encoder_rungs.QuantiserParameters(int(counts_per_rev))
        self.counts_per_rev, self.period_s, self.seed = self.parameters.counts_per_rev, float(period_s), int(seed)
        self._stored = {"zero_offset": float(zero_offset), "filter_bandwidth": float(filter_bandwidth)}
        self._apply_stored()

    def _apply_stored(self) -> None:
        self._live = dict(self._stored)
        self._t, self._last, self._velocity = 0.0, None, 0.0
        self._random = np.random.default_rng(self.seed)

    @property
    def _zero_offset(self) -> float:
        return self._live["zero_offset"]

    def _angles_at(self, times: np.ndarray) -> np.ndarray:
        """The shaft angle at each time: the rung functions read a vector of times (a delayed one at M1/M2)."""
        return np.array([self._angle(float(t)) for t in np.atleast_1d(times)], dtype=float)

    def _reported(self) -> float:
        if isinstance(self.parameters, _encoder_rungs.EccentricityParameters):
            return float(_encoder_rungs.read_eccentricity(self.parameters, self._angles_at, np.array([self._t]), self._random)[0])
        if isinstance(self.parameters, _encoder_rungs.NoiseLatencyParameters):
            return float(_encoder_rungs.read_noise_latency(self.parameters, self._angles_at, np.array([self._t]), self._random)[0])
        return float(_encoder_rungs.quantise(self.parameters, self._angles_at(np.array([self._t])))[0])

    def _read(self) -> JointState:
        self._t += self.period_s
        angle = self._reported()
        if self._last is not None:
            alpha = 1.0 - math.exp(-2 * math.pi * self._live["filter_bandwidth"] * self.period_s)
            self._velocity += alpha * ((angle - self._last) / self.period_s - self._velocity)
        self._last = angle
        return JointState(name=(self.name,), position=np.array([angle - self._zero_offset]),
                          velocity=np.array([self._velocity]), header=Header(stamp=self._t))

    def _settings(self) -> EncoderSettings:
        return EncoderSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "filter_bandwidth" in changes:
            _within(self.name, "filter_bandwidth", changes["filter_bandwidth"], 0.5 / self.period_s)  # Nyquist
        self._live.update(changes)

    def _reset(self) -> None:
        self._apply_stored()


GIB = 2**30


class _IdealReader(UtilityCalls, PartBase):
    """What every ideal computer part shares: the reader's `sample_period` (up to `max_sample_period`, s), a read count and
    a clock that advances one period per `read()`. No psutil, no sysfs."""

    settings_type: type[ReaderSettings] = ReaderSettings  # each ideal part sets its contract's subclass
    UTILITIES = _compute.UTILITIES

    def __init__(self, name: str, *, sample_period: float = 1.0, max_sample_period: float = 10.0) -> None:
        super().__init__(name)
        self.max_sample_period = float(max_sample_period)
        self._stored = {"sample_period": float(sample_period)}
        self._live = dict(self._stored)
        self._reads = 0

    def _tick(self) -> tuple[bool, float, Header]:
        """(first read, time since the first read, this read's header)."""
        first = self._reads == 0
        self._reads += 1
        period = self._live["sample_period"]
        return first, self._reads * period, Header(stamp=self._reads * period)

    def _settings(self) -> ReaderSettings:
        return self.settings_type(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "sample_period" in changes:
            _within(self.name, "sample_period", changes["sample_period"], self.max_sample_period)
        self._live.update(changes)

    def _reset(self) -> None:
        self._live = dict(self._stored)


class GenericComputeDriver(_IdealReader):
    """A made-up machine: its host name, board, uptime (from 1 h), a fixed load average, a synced clock and one
    filesystem. The reference the COMPUTE conformance rows are read against and a stand-in for viewer and recorder tests;
    its parts are `GenericCpuDriver`, `GenericMemoryDriver`, `GenericGpuDriver`, `GenericFanDriver`, `GenericDiskDriver`, `GenericNetworkInterfaceDriver`."""

    settings_type = ComputerSettings

    def _read(self) -> ComputerState:
        _first, elapsed, header = self._tick()
        return ComputerState(name=self.name, board="Ideal Board", uptime=3600.0 + elapsed, load_average=np.array([1.0, 0.8, 0.6]),
                             clock=ClockState(source="chrony", synced=True, offset=2e-6, server="ideal.pool"),
                             filesystems=("/",), filesystem_total=np.array([1000.0 * GIB]),
                             filesystem_used=np.array([400.0 * GIB]), filesystem_free=np.array([600.0 * GIB]), header=header)


class GenericCpuDriver(_IdealReader):
    """A made-up processor with `cores` logical cores, each loaded by a slow wave (one step per `read()`)."""

    settings_type = CpuSettings

    def __init__(self, name: str = "Ideal CPU", *, cores: int = 4, **reader: Any) -> None:
        super().__init__(name, **reader)
        self.cores = int(cores)

    def _read(self) -> CpuState:
        _first, elapsed, header = self._tick()
        load = 30.0 + 20.0 * np.sin(elapsed / 10.0 + np.arange(self.cores))
        return CpuState(model=self.name, load=load, frequency=np.full(self.cores, 4.7e9), temperature=45.0 + 0.2 * float(load.mean()),
                        logical_cores=self.cores, physical_cores=max(1, self.cores // 2), header=header)


class GenericMemoryDriver(_IdealReader):
    """A made-up 64 GiB of RAM, 24 GiB of it used, and 8 GiB of swap."""

    settings_type = MemorySettings

    def __init__(self, name: str = "memory", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> MemoryState:
        _first, _elapsed, header = self._tick()
        return MemoryState(total=64 * GIB, available=40 * GIB, used=24 * GIB, swap_total=8 * GIB, swap_used=0, header=header)


class GenericGpuDriver(_IdealReader):
    """A made-up 16 GiB graphics card at 10 % load."""

    settings_type = GpuSettings

    def __init__(self, name: str = "Ideal GPU", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> GpuState:
        _first, _elapsed, header = self._tick()
        return GpuState(name=self.name, index=0, uuid="GPU-00000000", bus_id="00000000:01:00.0", load=10.0, memory_used=2 * GIB,
                        memory_total=16 * GIB, temperature=40.0, power=30.0, power_limit=320.0, fan_duty=np.array([30.0, 30.0]),
                        clock=2.6e9, memory_clock=11.2e9, header=header)


class GenericFanDriver(_IdealReader):
    """A made-up fan at `rpm` and 40 % drive, its alarm clear."""

    settings_type = FanSettings

    def __init__(self, name: str = "CPU fan", *, rpm: float = 1200.0, **reader: Any) -> None:
        super().__init__(name, **reader)
        self.rpm = float(rpm)

    def _read(self) -> FanState:
        _first, _elapsed, header = self._tick()
        return FanState(name=self.name, rpm=self.rpm, duty=40.0, alarm=False, header=header)


class GenericDiskDriver(_IdealReader):
    """A made-up 1 TB drive holding "/". WHY None rates on the first read: a rate needs two samples (the contract's rule)."""

    settings_type = DiskSettings

    def __init__(self, name: str = "ideal0", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> DiskState:
        first, _elapsed, header = self._tick()
        return DiskState(name=self.name, model="Ideal SSD", serial="IDEAL0001", capacity=1000 * 10**9, temperature=38.0,
                         read_rate=None if first else 1e6, write_rate=None if first else 2e6, mountpoints=("/",), header=header)


class GenericNetworkInterfaceDriver(_IdealReader):
    """A made-up 1 Gbit/s interface, up."""

    settings_type = NetworkInterfaceSettings

    def __init__(self, name: str = "eth0", **reader: Any) -> None:
        super().__init__(name, **reader)

    def _read(self) -> NetworkInterfaceState:
        first, _elapsed, header = self._tick()
        return NetworkInterfaceState(name=self.name, up=True, link_speed=1e9, receive_rate=None if first else 1e5,
                                     send_rate=None if first else 5e4, header=header)


class GenericSwitchDriver(UtilityCalls, ActuatorBase):
    """A relay-switched load (kind "light"; docs/peps/0003) on robot_models' standard switch model (`SteppedSwitch`):
    on and off as commanded, read back, and its dead-man watchdog. No protocol, no device.

    Time: each `command()` and each `read()` is one `period_s` tick on the model; a read is a tick with no command, so
    the watchdog counts reads the way the board counts the time since its last ON / PING. WHY a read advances the
    clock (unlike the other ideal actuators, which advance on `command()` only): a watchdog is defined by time passing
    with NO command, which a twin that only moves on commands could never show.

    `watchdog_timeout` (s, 0 = latched) is the stored setting; a configured one is 0 or within `watchdog_range`
    (driver_iot_relay's board: 1..600 s), else ValueError and nothing changes."""

    settings_type = SwitchSettings
    command_type = SwitchCommand
    UTILITIES = _switch.UTILITIES

    def __init__(self, name: str, kind: str = "light", *, period_s: float = 0.01, watchdog_timeout: float = 0.0,
                 watchdog_range: tuple[float, float] = (1.0, 600.0)) -> None:
        if kind not in _switch.SWITCH_KINDS:
            raise ValueError(f"switch kind must be one of {_switch.SWITCH_KINDS}, got {kind!r}")
        super().__init__(name)
        self.kind, self.period_s, self.watchdog_range = kind, float(period_s), watchdog_range
        self._stored = SwitchSettings(watchdog_timeout=watchdog_timeout)
        self.model = SteppedSwitch(switching=self._stored, name=name)
        self._state: SwitchState = self.model(None, dt_s=0.0)

    def _read(self) -> SwitchState:
        self._state = self.model(None, dt_s=self.period_s)
        return self._state

    def _command(self, command: SwitchCommand) -> None:
        self._state = self.model(command, dt_s=self.period_s)

    def _settings(self) -> SwitchSettings:
        return SwitchSettings(watchdog_timeout=self.model.switching.watchdog_timeout)

    def _apply(self, changes: dict[str, Any]) -> None:
        timeout = float(changes["watchdog_timeout"])
        low, high = self.watchdog_range
        if timeout != 0.0 and not low <= timeout <= high:
            raise ValueError(f"{self.name!r}: watchdog_timeout must be 0 (latched) or {low:g}..{high:g} s, got {timeout:g}")
        self.model.switching = SwitchSettings(watchdog_timeout=timeout)

    def _reset(self) -> None:
        self.model = SteppedSwitch(switching=self._stored, name=self.name)
        self._state = self.model(None, dt_s=0.0)

    def _check_comms(self) -> dict[str, Any]:
        return {**super()._check_comms(), "on": self._state.on}

    def _identify(self) -> dict[str, Any]:
        was = self._state.on
        ticks = max(1, round(1.0 / self.period_s))
        for _ in range(ticks):  # WHY a command every tick: the flip is its own keep-alive, so a watchdog never cuts it
            self._command(SwitchCommand(name=(self.name,), on=not was))
        self._command(SwitchCommand(name=(self.name,), on=was))
        return {"flashed_s": ticks * self.period_s, "on": self._state.on}


RENAMED: dict[str, str] = {
    "IdealServo": "GenericServoDriver", "IdealCamera": "GenericCameraDriver", "IdealGripper": "GenericGripperDriver",
    "IdealConveyor": "GenericConveyorDriver", "IdealEncoder": "GenericEncoderDriver",
    "IdealComputer": "GenericComputeDriver", "IdealCpu": "GenericCpuDriver", "IdealMemory": "GenericMemoryDriver",
    "IdealGpu": "GenericGpuDriver", "IdealFan": "GenericFanDriver", "IdealDisk": "GenericDiskDriver",
    "IdealNetworkInterface": "GenericNetworkInterfaceDriver", "IdealSwitch": "GenericSwitchDriver",
}
"""Old Ideal* name -> its stock generic driver (docs/peps/0008); the old names import with a DeprecationWarning."""

__getattr__ = renamed(__name__, RENAMED, globals())

__all__ = [
    "GenericCameraDriver", "GenericComputeDriver", "GenericConveyorDriver", "GenericCpuDriver", "GenericDiskDriver",
    "GenericEncoderDriver", "GenericFanDriver", "GenericGpuDriver", "GenericGripperDriver", "GenericHyperspectralCameraDriver",
    "GenericMemoryDriver", "GenericNetworkInterfaceDriver", "GenericRgbCameraDriver", "GenericRgbdCameraDriver",
    "GenericServoDriver", "GenericSwitchDriver", "RENAMED",
]

