"""Today's implementations behind the part outsides: a robot_msgs `HardwareInterface`, and parts built on a servo.

    import math
    from robot_drivers import GenericServoDriver, ServoGripper
    hinge = GenericServoDriver("hinge", initial_rad=math.radians(30))
    claw = ServoGripper(hinge, name="claw", jaw_reach_m=0.06)  # a gripper whose jaw is that servo's hinge
    claw.read()                                                # JointState: width 0.06 m (2 x 0.06 x sin 30 deg)

`HardwareInterfaceServo(hw)` is the same for any one-joint robot_msgs `HardwareInterface` `hw` (e.g. sim2real's
``HardwareInterface.from_robot_description(rd, MujocoConfig(), config=pendulum.ROBOT_CONFIG)``), and
`HardwareInterfaceCamera(hw, name=..., kind=..., camera_info=...)` for one whose backend answers `capture()`.

WHY adapters and not a second interface (hardware_interface_agent analysis/context.md, P4 then P1): every sim2real
backend (MuJoCo, analytical, kinematic, the twins) and every real board already sits behind `HardwareInterface` with its
standard channels, so one adapter per part type makes all of them answer the part's outside, with no change to them.
They import robot_msgs only (robot_models' layer rule); the backends are passed in.

The backends' own setting names differ from the part's (sim2real's `cap_nm` is `ServoSettings.max_effort`, its camera's
`exposure_us` is `CameraSettings.exposure_time` in s): each adapter takes the map, defaulting to today's names.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from typing import Any

import numpy as np
from robot_msgs.control import GripperCommand, HardwareInterface, ServoCommand, ServoState
from robot_msgs.sensor import CameraInfo, CameraSettings, JointState
from robot_msgs.std import DiagnosticRecord, Header

from robot_drivers import camera as _camera
from robot_drivers import conveyor as _conveyor
from robot_drivers import encoder as _encoder
from robot_drivers import gripper as _gripper
from robot_drivers import servo as _servo
from robot_models.interfaces.base import ActuatorBase, PartBase, wiggle
from robot_drivers.camera import CAMERA_FRAMES
from robot_drivers.conveyor import ConveyorSettings
from robot_drivers.encoder import EncoderSettings
from robot_drivers.gripper import GripperSettings
from robot_drivers.driver_type import UtilityCalls
from robot_drivers.servo import ServoDriver, ServoSettings

SERVO_SETTING_NAMES: Mapping[str, tuple[str, float]] = {"max_effort": ("cap_nm", 1.0), "watchdog_timeout": ("watchdog_s", 1.0)}
"""ServoSettings field -> (the backend's setting name, its unit in SI): sim2real's and robot_msgs' names today."""
CAMERA_SETTING_NAMES: Mapping[str, tuple[str, float]] = {"exposure_time": ("exposure_us", 1e-6), "gain": ("gain_db", 1.0)}
"""CameraSettings field -> (the backend's setting name, its unit in SI): sim2real's camera twin's names today."""


class _OnHardwareInterface:
    """What the servo and camera adapters share: settings through the interface's own configure, its channels, and a
    reset that rebuilds the backend from the BackendConfig it was opened with (so live settings are lost, as a reboot)."""

    hw: HardwareInterface

    def _bind(self, hw: HardwareInterface, names: Mapping[str, tuple[str, float]]) -> None:
        if not isinstance(hw, HardwareInterface):
            raise TypeError(f"an adapter takes a robot_msgs HardwareInterface, got {type(hw).__name__}")
        self.hw, self._names = hw, dict(names)
        self._stored_config = hw.backend_config  # the reset target: the BackendConfig as opened, before any configure

    @property
    def simulated(self) -> bool:  # type: ignore[override]
        return bool(self.hw.simulated)

    def _hw_settings(self) -> dict[str, float]:
        declared = self.hw.settings()
        out = {}
        for field_name, (backend_name, unit) in self._names.items():
            if backend_name in declared and not isinstance(declared[backend_name], bool):
                out[field_name] = float(declared[backend_name]) * unit
        return out

    def _hw_apply(self, changes: dict[str, Any]) -> None:
        backend = {}
        for field_name, value in changes.items():
            backend_name, unit = self._names[field_name]
            backend[backend_name] = float(value) / unit
        try:
            self.hw.configure(**backend)
        except RuntimeError as error:  # it took the value but read back another: still a refusal to the caller
            raise ValueError(str(error)) from error

    def _hw_reset(self) -> None:
        hw = self.hw
        if self._stored_config is None or hw.config is None:
            raise RuntimeError("reset rebuilds from the BackendConfig and RobotConfig from_robot_description recorded; "
                               "this interface was built from a table")
        fresh = HardwareInterface.from_robot_description(hw.description, self._stored_config, config=hw.config,
                                                         parameters=hw.parameters)
        old, self.hw = hw, fresh
        old.close()

    def status(self) -> str:
        return "offline" if self._closed else self.hw.status()  # type: ignore[attr-defined]

    def diagnostics(self) -> DiagnosticRecord:
        record = self.hw.diagnostics()
        return record.replace(path=self.name, mode=self.status())  # type: ignore[attr-defined]

    def _close(self) -> None:
        self.hw.close()


class HardwareInterfaceServo(UtilityCalls, _OnHardwareInterface, ActuatorBase):
    """One joint of a robot_msgs HardwareInterface as a `ServoDriver`. `joint` None = its only joint (refused if it has more)."""

    settings_type = ServoSettings
    command_type = ServoCommand
    UTILITIES = _servo.UTILITIES

    def __init__(self, hw: HardwareInterface, *, joint: str | None = None,
                 setting_names: Mapping[str, tuple[str, float]] = SERVO_SETTING_NAMES) -> None:
        names = tuple(hw.joint_names)
        if joint is None:
            if len(names) != 1:
                raise ValueError(f"{hw!r} drives {list(names)}: name the joint this servo is")
            joint = names[0]
        if joint not in names:
            raise ValueError(f"{hw!r} has no joint {joint!r}; it drives {list(names)}")
        ActuatorBase.__init__(self, joint)
        self._bind(hw, setting_names)
        self.period_s = float(hw.period_s)

    def _read(self) -> ServoState:
        state = self.hw.read()
        i = tuple(state.name).index(self.name)

        def pick(values: Any) -> Any:
            return None if values is None else np.asarray(values)[i:i + 1]

        return ServoState(name=(self.name,), position=pick(state.position), velocity=pick(state.velocity),
                          effort=pick(state.effort), header=state.header, seq=state.seq, truth=None)

    def _command(self, command: ServoCommand) -> None:
        self.hw.write(command)

    def _settings(self) -> ServoSettings:
        return ServoSettings(**self._hw_settings())

    def _apply(self, changes: dict[str, Any]) -> None:
        self._hw_apply(changes)

    def _reset(self) -> None:
        self._hw_reset()

    def _identify(self) -> dict[str, Any]:
        return wiggle(self, amplitude_rad=math.radians(5.0), cycles=3, hz=1.0, period_s=self.period_s)


class HardwareInterfaceCamera(UtilityCalls, _OnHardwareInterface, PartBase):
    """A camera behind a robot_msgs HardwareInterface (its backend answers `capture()`, as run_hw_sequence reads it) as a
    `CameraDriver` of `kind`. `camera_info` is what the camera reports (a CameraInfo, or a function returning one); `frame`
    turns the backend's capture into the kind's frame (None: the capture is that frame already)."""

    settings_type = CameraSettings
    UTILITIES = _camera.UTILITIES

    def __init__(self, hw: HardwareInterface, *, name: str, kind: str, camera_info: CameraInfo | Callable[[], CameraInfo],
                 frame: Callable[[Any], Any] | None = None,
                 setting_names: Mapping[str, tuple[str, float]] = CAMERA_SETTING_NAMES) -> None:
        if kind not in CAMERA_FRAMES:
            raise ValueError(f"camera kind {kind!r} is not one of {sorted(CAMERA_FRAMES)}")
        PartBase.__init__(self, name)
        self._bind(hw, setting_names)
        self.kind, self._info, self._frame = kind, camera_info, frame

    def _read(self) -> Any:
        self.hw.read()  # the interface's own bookkeeping: status initialization -> operational
        capture = getattr(self.hw.backend, "capture", None)
        if not callable(capture):
            raise TypeError(f"{type(self.hw.backend).__name__} has no capture()")
        raw = capture()
        return raw if self._frame is None else self._frame(raw)

    def camera_info(self) -> CameraInfo:
        return self._info() if callable(self._info) else self._info

    def _settings(self) -> CameraSettings:
        return CameraSettings(**self._hw_settings())

    def _apply(self, changes: dict[str, Any]) -> None:
        self._hw_apply(changes)

    def _reset(self) -> None:
        self._hw_reset()

    def _identify(self) -> dict[str, Any]:
        frame = self.read()
        return {"frame": type(frame).__name__, "stamp": float(frame.header.stamp)}


# ---------------------------------------------------------------------------------------------------- parts on a servo


class _OnServo:
    """A part whose drive is a `ServoDriver`: its channels are the servo's, re-pathed; its reset is the servo's reset."""

    servo: ServoDriver

    @property
    def simulated(self) -> bool:  # type: ignore[override]
        return bool(self.servo.simulated)

    def status(self) -> str:
        return "offline" if self._closed else self.servo.status()  # type: ignore[attr-defined]

    def diagnostics(self) -> DiagnosticRecord:
        record = self.servo.diagnostics()
        return record.replace(path=self.name, mode=self.status())  # type: ignore[attr-defined]

    def _servo_reset(self) -> None:
        result = self.servo.run("reset")
        if not result.ok:
            raise RuntimeError(f"the servo's reset failed: {result.message}")

    def _close(self) -> None:
        self.servo.close()


class ServoGripper(UtilityCalls, _OnServo, ActuatorBase):
    """A hinge claw: each moving jaw's tip is `jaw_reach_m` from the hinge, so the aperture is
    ``moving_jaws * reach * sin(angle)`` (angle 0 = shut; 2 for two mirrored jaws, 1 for a jaw against a fixed finger)
    and the grip force at the tip is ``torque / reach``. `max_effort` (N) caps the servo's torque; the
    jaw speed is not settable on a bare hinge (None)."""

    settings_type = GripperSettings
    command_type = GripperCommand
    UTILITIES = _gripper.UTILITIES

    def __init__(self, servo: ServoDriver, *, name: str, jaw_reach_m: float, moving_jaws: int = 2,
                 max_effort: float | None = None) -> None:
        ActuatorBase.__init__(self, name)
        if not jaw_reach_m > 0 or moving_jaws not in (1, 2):
            raise ValueError("jaw_reach_m must be > 0 and moving_jaws 1 or 2")
        self.servo, self.reach, self.jaws = servo, float(jaw_reach_m), int(moving_jaws)
        if max_effort is not None:
            servo.configure(ServoSettings(max_effort=max_effort * self.reach))

    def _width(self, angle: float) -> float:
        return self.jaws * self.reach * math.sin(min(max(angle, 0.0), math.pi / 2))

    def _read(self) -> JointState:
        state = self.servo.read()
        angle = float(np.asarray(state.position, dtype=float)[0])
        torque = 0.0 if state.effort is None else abs(float(np.asarray(state.effort, dtype=float)[0]))
        return JointState(name=(self.name,), position=np.array([self._width(angle)]), velocity=np.zeros(1),
                          effort=np.array([torque / self.reach]), header=state.header)

    def _command(self, command: GripperCommand) -> None:
        half = min(command.width / (self.jaws * self.reach), 1.0)
        angle = math.asin(half)
        self.servo.command(ServoCommand(name=(self.servo.name,), position=np.array([angle]), velocity=np.zeros(1),
                                        max_effort=np.array([command.max_effort * self.reach])))

    def _settings(self) -> GripperSettings:
        torque = self.servo.settings().max_effort
        return GripperSettings(max_effort=None if torque is None else torque / self.reach)

    def _apply(self, changes: dict[str, Any]) -> None:
        self.servo.configure(ServoSettings(max_effort=changes["max_effort"] * self.reach))

    def _reset(self) -> None:
        self._servo_reset()

    def _identify(self) -> dict[str, Any]:
        start = float(np.asarray(self.read().position, dtype=float)[0])
        twitch = max(0.0, start - 0.005) if start >= 0.005 else start + 0.005
        for target in (twitch, start):
            for _ in range(50):
                self.command(GripperCommand(width=target, max_effort=1.0))
        return {"start_m": start, "twitch_m": twitch, "end_m": float(np.asarray(self.read().position, dtype=float)[0])}


class ServoConveyor(UtilityCalls, _OnServo, ActuatorBase):
    """A belt on a drum of `drum_radius_m` turned by `servo`. The belt speed is the drive's job here: it ramps at
    `acceleration` up to `max_speed` (the conveyor's settings, kept by this driver) and integrates the drum's position
    target, because today's simulated servos take no velocity-only command (a NaN position)."""

    settings_type = ConveyorSettings
    command_type = ServoCommand
    UTILITIES = _conveyor.UTILITIES

    def __init__(self, servo: ServoDriver, *, name: str, drum_radius_m: float, max_speed: float = 0.5,
                 acceleration: float = 1.0, speed_limit: float = 2.0) -> None:
        ActuatorBase.__init__(self, name)
        if not drum_radius_m > 0:
            raise ValueError("drum_radius_m must be > 0")
        self.servo, self.radius, self.speed_limit = servo, float(drum_radius_m), float(speed_limit)
        self.period_s = float(getattr(servo, "period_s", 0.01))
        self._stored = {"max_speed": float(max_speed), "acceleration": float(acceleration)}
        self._live = dict(self._stored)
        self._v = 0.0
        self._target: float | None = None

    def _read(self) -> JointState:
        state = self.servo.read()
        angle = float(np.asarray(state.position, dtype=float)[0])
        speed = 0.0 if state.velocity is None else float(np.asarray(state.velocity, dtype=float)[0])
        return JointState(name=(self.name,), position=np.array([angle * self.radius]), velocity=np.array([speed * self.radius]),
                          header=state.header)

    def _command(self, command: ServoCommand) -> None:
        mode = command.mode[0] if command.mode is not None else "position"
        cap = self._live["max_speed"]
        asked = 0.0 if command.velocity is None else float(np.asarray(command.velocity, dtype=float)[0])
        goal = 0.0 if mode != "position" else float(np.clip(asked, -cap, cap))
        dv = self._live["acceleration"] * self.period_s
        self._v = float(np.clip(goal, self._v - dv, self._v + dv))
        if self._target is None:
            self._target = float(np.asarray(self.servo.read().position, dtype=float)[0])
        self._target += self._v / self.radius * self.period_s
        self.servo.command(ServoCommand(name=(self.servo.name,), position=np.array([self._target]),
                                        velocity=np.array([self._v / self.radius])))

    def _settings(self) -> ConveyorSettings:
        return ConveyorSettings(**self._live)

    def _apply(self, changes: dict[str, Any]) -> None:
        if changes.get("max_speed", 0.0) > self.speed_limit:
            raise ValueError(f"{self.name!r}: max_speed {changes['max_speed']} is above its limit {self.speed_limit}")
        self._live.update(changes)

    def _reset(self) -> None:
        self._servo_reset()
        self._live, self._v, self._target = dict(self._stored), 0.0, None

    def _identify(self) -> dict[str, Any]:
        start = float(np.asarray(self.read().position, dtype=float)[0])
        jog = ServoCommand(name=(self.name,), position=np.array([math.nan]), velocity=np.array([0.02]))
        stop = ServoCommand(name=(self.name,), position=np.array([math.nan]), mode=("stop",))
        for command, seconds in ((jog, 1.0), (stop, 0.5)):
            for _ in range(int(round(seconds / self.period_s))):
                self.command(command)
        return {"travel_m": round(float(np.asarray(self.read().position, dtype=float)[0]) - start, 6)}


class ServoEncoder(UtilityCalls, _OnServo, PartBase):
    """The encoder on a servo's shaft, read only: the servo's position minus `zero_offset`. No filter here (the servo's
    own velocity is passed through), so `filter_bandwidth` is not supported (None)."""

    settings_type = EncoderSettings
    UTILITIES = _encoder.UTILITIES

    def __init__(self, servo: ServoDriver, *, name: str, zero_offset: float = 0.0) -> None:
        PartBase.__init__(self, name)
        self.servo = servo
        self._stored = float(zero_offset)
        self._offset = self._stored

    def _read(self) -> JointState:
        state = self.servo.read()
        angle = float(np.asarray(state.position, dtype=float)[0])
        velocity = None if state.velocity is None else np.asarray(state.velocity, dtype=float)[:1]
        return JointState(name=(self.name,), position=np.array([angle - self._offset]), velocity=velocity,
                          header=Header(stamp=float(state.header.stamp) if state.header.stamp is not None else time.time()))

    def _settings(self) -> EncoderSettings:
        return EncoderSettings(zero_offset=self._offset)

    def _apply(self, changes: dict[str, Any]) -> None:
        self._offset = float(changes["zero_offset"])

    def _reset(self) -> None:
        self._servo_reset()
        self._offset = self._stored


__all__ = [
    "CAMERA_SETTING_NAMES", "HardwareInterfaceCamera", "HardwareInterfaceServo", "SERVO_SETTING_NAMES", "ServoConveyor",
    "ServoEncoder", "ServoGripper",
]
