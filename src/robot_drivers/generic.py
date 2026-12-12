"""The GENERIC DRIVER: the stock driver every vendor driver extends, with an ideal firmware and no vendor.

    from robot_msgs.control import ServoCommand
    import numpy as np
    from robot_drivers.generic import GenericFOCDriver
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    servo = GenericFOCDriver("hinge", model=joint_model_part(RigidJointModel(), name="hinge"))
    servo.command(ServoCommand(name=("hinge",), position=np.array([0.5])))  # one board period
    servo.read()                                                             # ServoState
    servo.tick()                                                             # the board's loop runs on, no new command

Zach, 2026-12-10: "that's why I feel you need almost like this ideal driver or something, no? A generic driver is what
you need so that you can use it even without like a specific manufacturer's driver. Yeah, very important."

The burger (docs/peps/0008, 0011): your code -> OUTSIDE contract (SERVO, CAMERA_RGBD) -> DRIVER -> real device | its
FIRMWARE -> INNER contract (JOINT_MODEL, CAMERA_MODEL) -> a robot_models MODEL. A generic driver is that middle layer
with a textbook firmware: it answers the outside and pushes on ANY model only through the inner contract, so swapping
the model is one argument. A vendor driver is this driver with the vendor's firmware copied in (docs/peps/0012).

The servo's firmware is a pure core over data plus a thin shell:

- `FirmwareState` (frozen): the settings table, the loop, the latched command, the measured joint, the watchdog;
- `sense(state, position, velocity)` and `step(state, command | None, dt) -> (state, effort)`: pure, nothing mutated;
- `GenericFOCDriver` (was `GenericServo`, still importable under that name, deprecated) holds one state, reads the model's `JointState`, steps, and sends `JointCommand(mode="effort")`.

The loop is `PdLoop` (position + velocity loop with feedforward; a ServoCommand's stiffness / damping replace its gains
when given) or `IdealLoop` (the ideal drive's inverse dynamics: the torque that puts the known inertia on the
rate-limited target in one period; what `IdealServo` runs). Settings: max_effort (each push is clamped to it),
max_velocity (the setpoint is rate-limited to it), watchdog_timeout (no fresh command for longer: zero effort, reported
in `diagnostics()`); a configure above the driver's limits is refused (ValueError, PEP 0005), never clamped.

The camera's firmware is the `CameraConfig` table (exposure_time, gain; frame_rate fixed) and the developing of the
model's linear float frame into what the device sends (rgb8 colour, 32FC1 depth): `GenericCamera`.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import Any, ClassVar

import numpy as np
from robot_msgs.control import JointCommand, ServoCommand, ServoState
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraInfo, CameraConfig, Image, RgbdFrame
from robot_msgs.std import DiagnosticRecord, Header

from robot_drivers import camera as _camera
from robot_drivers import servo as _servo
from robot_models.interfaces.base import ActuatorBase, PartBase, wiggle
from robot_models.interfaces.core import UtilityResult
from robot_drivers.camera import CAMERA_FRAMES
from robot_drivers.foc import model_slot
from robot_drivers.servo import ServoConfig
from robot_drivers.utilities import StandardUtilities
from robot_models.interfaces.signatures import InnerModel

# WHY these defaults (an M0 joint of 0.01 kg.m^2, rigid's and the servo ladder's default inertia): kp = J w^2 and
# kd = 2 J w at w = 50 rad/s, critically damped, stable at a 1-2 ms board period; a heavier joint is slower, not unstable.
DEFAULT_KP_NM_RAD = 25.0
DEFAULT_KD_NM_S_RAD = 1.0
# WHY 0.1 s: moteus' servo.default_timeout_s; a board that stops hearing from its host stops pushing.
DEFAULT_WATCHDOG_TIMEOUT_S = 0.1
DEFAULT_PERIOD_S = 0.001


# ---------------------------------------------------------------------------------------------- servo firmware: data


@dataclass(frozen=True)
class PdLoop:
    """A textbook position + velocity loop: effort = kp (setpoint - q) + kd (velocity ref - v) + feedforward."""

    kp_nm_rad: float = DEFAULT_KP_NM_RAD
    kd_nm_s_rad: float = DEFAULT_KD_NM_S_RAD


@dataclass(frozen=True)
class IdealLoop:
    """The ideal drive: the torque that puts `inertia_kg_m2` on the rate-limited target velocity in one period.
    It knows only the inertia, so a model's friction shows in the motion instead of being cancelled."""

    inertia_kg_m2: float


@dataclass(frozen=True)
class FirmwareConfig:
    """The board's settings table (SI). `watchdog_timeout` None: this firmware has no watchdog."""

    max_effort: float
    max_velocity: float
    watchdog_timeout: float | None


@dataclass(frozen=True)
class LatchedCommand:
    """The last ServoCommand, as the board keeps it until the next one (NaN position: velocity mode)."""

    target_rad: float = math.nan
    velocity_rad_s: float = 0.0
    feedforward_nm: float = 0.0
    stiffness: float | None = None
    damping: float | None = None
    max_effort: float | None = None
    mode: str = "position"


@dataclass(frozen=True)
class FirmwareState:
    settings: FirmwareConfig
    loop: PdLoop | IdealLoop
    command: LatchedCommand | None = None  # None: nothing commanded since power-up (or reset)
    setpoint_rad: float | None = None  # where the rate-limited position loop is now
    position_rad: float = 0.0  # measured, by `sense`
    velocity_rad_s: float = 0.0
    since_command_s: float = 0.0
    watchdog_tripped: bool = False
    effort_nm: float = 0.0


# ---------------------------------------------------------------------------------------------- servo firmware: pure core


def _joint_now(joint: Any) -> tuple[float, float]:
    """(position, velocity) of the model's latest JointState; at rest at 0 before it has computed one (None)."""
    if joint is None:
        return 0.0, 0.0
    return _first(joint.position, 0.0), _first(joint.velocity, 0.0)


def _first(values: Any, default: float) -> float:
    if values is None:
        return default
    value = float(np.asarray(values, dtype=float).reshape(-1)[0])
    return value


def latch(command: ServoCommand) -> LatchedCommand:
    """What the board keeps of one ServoCommand (its first joint)."""
    velocity = _first(command.velocity, 0.0)
    feedforward = _first(command.feedforward_effort, 0.0)
    stiffness = _first(command.stiffness, math.nan)
    damping = _first(command.damping, math.nan)
    cap = _first(command.max_effort, math.nan)
    return LatchedCommand(target_rad=_first(command.position, math.nan),
                          velocity_rad_s=velocity if math.isfinite(velocity) else 0.0,
                          feedforward_nm=feedforward if math.isfinite(feedforward) else 0.0,
                          stiffness=stiffness if math.isfinite(stiffness) else None,
                          damping=damping if math.isfinite(damping) else None,
                          max_effort=cap if math.isfinite(cap) else None,
                          mode=command.mode[0] if command.mode is not None else "position")


def sense(state: FirmwareState, position_rad: float, velocity_rad_s: float) -> FirmwareState:
    """The board samples its encoder."""
    return replace(state, position_rad=float(position_rad), velocity_rad_s=float(velocity_rad_s))


def configure(state: FirmwareState, changes: Mapping[str, float]) -> FirmwareState:
    """New settings table (already checked by the shell)."""
    return replace(state, settings=replace(state.settings, **changes))


def _clip(value: float, limit: float) -> float:
    return min(max(value, -limit), limit)


def _ideal_effort(loop: IdealLoop, state: FirmwareState, command: LatchedCommand | None, dt: float) -> float:
    """IdealServo's drive, unchanged: one period's rate-limited step, by inverse dynamics on the known inertia."""
    if command is None:
        return 0.0
    limit = state.settings.max_velocity * dt
    if command.mode != "position":
        step_rad = 0.0  # WHY: an ideal drive that is told to stop brakes to rest where it is
    elif math.isfinite(command.target_rad):
        step_rad = _clip(command.target_rad - state.position_rad, limit)
    else:
        step_rad = _clip(command.velocity_rad_s * dt, limit)
    return loop.inertia_kg_m2 * (step_rad / dt - state.velocity_rad_s) / dt


def _pd_effort(loop: PdLoop, state: FirmwareState, command: LatchedCommand | None,
               dt: float) -> tuple[float, float | None]:
    """(effort before the cap, the new setpoint)."""
    if command is None or command.mode != "position":
        return 0.0, None  # WHY: a stopped or never-commanded board pushes nothing (moteus' stop mode)
    max_velocity = state.settings.max_velocity
    kp = loop.kp_nm_rad if command.stiffness is None else command.stiffness
    kd = loop.kd_nm_s_rad if command.damping is None else command.damping
    velocity_ref = _clip(command.velocity_rad_s, max_velocity)
    if not math.isfinite(command.target_rad):  # velocity mode: no position term
        return kd * (velocity_ref - state.velocity_rad_s) + command.feedforward_nm, None
    previous = state.position_rad if state.setpoint_rad is None else state.setpoint_rad
    step_rad = _clip(command.target_rad - previous, max_velocity * dt)
    setpoint = previous + step_rad
    if setpoint != command.target_rad:  # still ramping: the loop tracks the ramp's own velocity
        velocity_ref = step_rad / dt
    effort = kp * (setpoint - state.position_rad) + kd * (velocity_ref - state.velocity_rad_s) + command.feedforward_nm
    return effort, setpoint


def step(state: FirmwareState, command: ServoCommand | LatchedCommand | None, dt: float) -> tuple[FirmwareState, float]:
    """One board period: latch a fresh command (None: keep the last one), run the watchdog and the loop, cap the effort.
    Returns the new state and the effort to push on the model (N.m). `state` is left untouched."""
    if command is not None:
        latched = command if isinstance(command, LatchedCommand) else latch(command)
        state = replace(state, command=latched, since_command_s=0.0, watchdog_tripped=False)
    else:
        state = replace(state, since_command_s=state.since_command_s + dt)
    timeout = state.settings.watchdog_timeout
    if state.command is not None and timeout is not None and state.since_command_s > timeout:
        state = replace(state, watchdog_tripped=True)
    if state.watchdog_tripped:
        return replace(state, setpoint_rad=None, effort_nm=0.0), 0.0
    if isinstance(state.loop, IdealLoop):
        # WHY no cap on the ideal drive: it never needs one (IdealServo's documented behaviour; its numbers are pinned)
        effort = _ideal_effort(state.loop, state, state.command, dt)
        return replace(state, effort_nm=effort), effort
    effort, setpoint = _pd_effort(state.loop, state, state.command, dt)
    cap = state.settings.max_effort
    if state.command is not None and state.command.max_effort is not None:
        cap = min(cap, state.command.max_effort)
    effort = _clip(effort, cap) + 0.0  # + 0.0: never a -0.0 on the wire
    return replace(state, setpoint_rad=setpoint, effort_nm=effort), effort


# ---------------------------------------------------------------------------------------------- shared shell bits


class _TakesMappings:
    """`configure` also takes a plain mapping of the settings' fields (`{"max_effort": 0.2}`); an unknown field is a
    TypeError, exactly as for a non-settings value (PEP 0005)."""

    def configure(self, changes: Any) -> Any:
        if isinstance(changes, Mapping):
            try:
                changes = self.settings_type(**changes)
            except TypeError as error:
                raise TypeError(f"{self.name!r}: {dict(changes)!r} is not {self.settings_type.__name__} fields: {error}") from None
        return super().configure(changes)


def _within(owner: str, name: str, value: float, high: float) -> None:
    if value > high:
        raise ValueError(f"{owner}: {name}={value} is above its limit {high}")


def _period_of(model: InnerModel, period_s: float | None) -> tuple[float, int]:
    """(board period, model ticks per board period). The board's loop runs once per model tick; a stepped or
    free-running model has no tick of its own, so the loop runs once per board period."""
    model_period = model.period_s
    if period_s is None:
        period_s = float(model_period) if model_period is not None else DEFAULT_PERIOD_S
    period_s = float(period_s)
    if not (math.isfinite(period_s) and period_s > 0.0):
        raise ValueError(f"period_s must be finite and > 0, got {period_s}")
    if model_period is None:
        return period_s, 1
    ticks = round(period_s / float(model_period))
    if ticks < 1 or not math.isclose(ticks * float(model_period), period_s, rel_tol=1e-9):
        raise ValueError(f"period_s {period_s} s is not a whole number of the model's {model_period} s ticks")
    return period_s, ticks


# ---------------------------------------------------------------------------------------------- the servo


class GenericFOCDriver(StandardUtilities, _TakesMappings, ActuatorBase):
    """A FOC driver (`robot_drivers.foc.FocDriver`, docs/peps/0004) with a textbook firmware: SERVO on the outside, the
    model slot underneath, pushed through effort commands. One possible implementation of the type; driver_moteus'
    `MoteusServoPart` is another, over the same slot.

    `model` is anything the slot takes (`robot_drivers.foc.model_slot`, robot_models docs/peps/0013): a bare float
    `JointModel` (put behind JOINT_MODEL at the default tick), a part answering JOINT_MODEL
    (`joint_model_part(...)`: rigid, a servo ladder rung, one joint of a MuJoCo world), a stepped callable
    (`SteppedRigidJoint`, a plain function: pushed as `model(command, dt_s=...)`) or a free-running model
    (`FreeRunning`, a live sim: `write(command)` / `read()`). Each `command()` or `tick()` advances one `period_s`
    (default: the model's tick, else 1 ms), the firmware running once per model tick. Before the model has computed
    anything (a stepped or free-running one, before its first tick) the firmware senses the joint at rest at 0. `loop` is `PdLoop()` by default, `IdealLoop(inertia)` for the ideal drive. `max_effort` /
    `max_velocity` are the live settings, refused above `effort_limit` / `velocity_limit`; `watchdog_timeout` None
    gives a board without a watchdog (the setting then reads as unsupported).

    Beyond the servo's required utilities it offers its optional ones: `clear_faults` (a tripped watchdog), `set_zero`
    (an offset kept in the board, as moteus keeps its zero offset: a reboot does not clear it) and `startup`
    (check_comms, then clear_faults)."""

    settings_type = ServoConfig
    command_type = ServoCommand
    UTILITIES = _servo.UTILITIES + _servo.OPTIONAL_UTILITIES
    STARTUP_STEPS = ("check_comms", "clear_faults")

    def __init__(self, name: str, *, model: Any, period_s: float | None = None, loop: PdLoop | IdealLoop | None = None,
                 max_effort: float = 4.0, max_velocity: float = 2.0,
                 watchdog_timeout: float | None = DEFAULT_WATCHDOG_TIMEOUT_S, effort_limit: float = 10.0,
                 velocity_limit: float = math.inf) -> None:
        super().__init__(name)
        self.model = model
        # WHY the shared slot, not InnerModel.of here: every FOC driver takes the same models (docs/peps/0004)
        self.inner = model_slot(model, name=name)
        self.period_s, self.model_ticks = _period_of(self.inner, period_s)
        self.effort_limit, self.velocity_limit = float(effort_limit), float(velocity_limit)
        self.loop = loop if loop is not None else PdLoop()
        self._stored = FirmwareConfig(float(max_effort), float(max_velocity),
                                        None if watchdog_timeout is None else float(watchdog_timeout))
        self._t = 0.0
        self._zero_rad = 0.0  # the outside's zero, in the model's frame (set_zero)
        self.firmware = self._power_up()

    def _power_up(self) -> FirmwareState:
        position, velocity = _joint_now(self.inner.read())
        return sense(FirmwareState(settings=self._stored, loop=self.loop), position, velocity)

    # ---- the board's loop: sense, step, push (only through the inner contract)
    def _run(self, command: ServoCommand | None) -> None:
        dt = self.period_s / self.model_ticks
        for tick in range(self.model_ticks):
            state = sense(self.firmware, *_joint_now(self.inner.read()))
            self.firmware, effort = step(state, command if tick == 0 else None, dt)
            self.inner.push(JointCommand(joint=self.inner.name, mode="effort", feedforward_effort=effort), dt_s=dt)
        self._t += self.period_s

    def _command(self, command: ServoCommand) -> None:
        if self._zero_rad and command.position is not None:  # WHY: the firmware runs in the model's frame
            command = replace(command, position=np.asarray(command.position, dtype=float) + self._zero_rad)
        self._run(command)

    def tick(self) -> None:
        """One board period with no new command: the loop runs on the latched one, and the watchdog counts."""
        if self._closed:
            raise RuntimeError(f"{self.name!r} is closed")
        self._run(None)

    def _read(self) -> ServoState:
        joint = self.inner.read()
        position, velocity = _joint_now(joint)
        effort = getattr(joint, "effort", None)
        effort = effort if effort is not None else np.array([self.firmware.effort_nm])
        return ServoState(name=(self.name,), position=np.array([position - self._zero_rad]), velocity=np.array([velocity]),
                          effort=np.array([_first(effort, 0.0)]), header=Header(stamp=self._t))

    # ---- the watchdog, as data
    def diagnostics(self) -> DiagnosticRecord:
        record = super().diagnostics()
        if record.level == "ok" and not self._closed and self.firmware.watchdog_tripped:
            return replace(record, level="warn", code="WatchdogTimeout",
                           message=f"no command for {self.firmware.since_command_s:.3f} s (> watchdog_timeout "
                                   f"{self.firmware.settings.watchdog_timeout} s): pushing zero effort")
        return record

    # ---- settings
    def _settings(self) -> ServoConfig:
        table = self.firmware.settings
        return ServoConfig(max_effort=table.max_effort, max_velocity=table.max_velocity,
                             watchdog_timeout=table.watchdog_timeout)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "max_effort" in changes:
            _within(self.name, "max_effort", changes["max_effort"], self.effort_limit)
        if "max_velocity" in changes:
            _within(self.name, "max_velocity", changes["max_velocity"], self.velocity_limit)
        self.firmware = configure(self.firmware, changes)

    def _reset(self) -> None:
        result = self.inner.reset()
        if not result.ok:
            raise RuntimeError(f"{self.name!r}: the model did not reset: {result.message}")
        self._t = 0.0
        self.firmware = self._power_up()

    def _identify(self) -> dict[str, Any]:
        return wiggle(self, amplitude_rad=math.radians(5.0), cycles=3, hz=1.0, period_s=self.period_s)

    # ---- the servo's optional utilities (robot_drivers.servo: ServoDriver.clear_faults / set_zero)
    def clear_faults(self) -> UtilityResult:
        return self.run("clear_faults")

    def set_zero(self) -> UtilityResult:
        return self.run("set_zero")

    def _clear_faults(self) -> dict[str, Any]:
        tripped = self.firmware.watchdog_tripped
        if tripped:  # WHY drop the stale command too: cleared, the board waits for a fresh one instead of re-tripping
            self.firmware = replace(self.firmware, watchdog_tripped=False, command=None, since_command_s=0.0,
                                    setpoint_rad=None, effort_nm=0.0)
        return {"changed": tripped}

    def _set_zero(self) -> dict[str, Any]:
        position, _ = _joint_now(self.inner.read())
        self._zero_rad = float(position)
        return {"offset_rad": self._zero_rad, "changed": True}


# ---------------------------------------------------------------------------------------------- the camera


def develop_rgb8(color: np.ndarray) -> np.ndarray:
    """The generic ISP: linear float colour in [0, 1] -> rgb8 (clipped, rounded). No gamma: an ideal sensor."""
    return np.round(np.clip(np.asarray(color, dtype=float), 0.0, 1.0) * 255).astype(np.uint8)


class GenericCamera(StandardUtilities, _TakesMappings, PartBase):
    """CAMERA_RGB / CAMERA_RGBD on the outside, CAMERA_MODEL underneath: each `read()` commands one frame from `model`
    at the live exposure and gain (and `pose`, None = the scene's own camera), and develops it. `model` is anything
    with the `camera_model` signature (docs/peps/0013): a part (`camera_model_part`), a stepped callable
    (`SteppedCamera`: `model(settings, pose, dt_s=one frame period)`) or a free-running one (`write` / `read`).

    The firmware's settings table: exposure_time (s, up to `max_exposure_time`), gain (dB, 0 to `max_gain`), frame_rate
    fixed (a change is refused). A frame is stamped `frames / frame_rate + latency_s`, in `<name>_optical`. Exposure
    changes the pixels, never the depth."""

    settings_type = CameraConfig
    UTILITIES = _camera.UTILITIES
    KINDS: ClassVar[tuple[str, ...]] = ("rgb", "rgbd")

    def __init__(self, name: str, *, model: Any, kind: str = "rgbd", frame_rate: float = 30.0,
                 exposure_time: float = 0.004, gain: float = 0.0, max_exposure_time: float = 0.1, max_gain: float = 24.0,
                 latency_s: float = 0.0, pose: Pose | None = None) -> None:
        super().__init__(name)
        if kind not in CAMERA_FRAMES or kind not in self.KINDS:
            raise ValueError(f"camera kind {kind!r}: {type(self).__name__} makes {list(self.KINDS)}")
        self.kind, self.model, self.pose = kind, model, pose
        self.inner = InnerModel.of(model)  # WHY one adapter chosen by what the model is (PEP 0013 step 2)
        self.period_s, self.latency_s = 1.0 / float(frame_rate), float(latency_s)
        self._limits = {"exposure_time": float(max_exposure_time), "gain": float(max_gain)}
        self._stored = {"exposure_time": float(exposure_time), "gain": float(gain)}
        self._live = dict(self._stored)
        self._frames = 0

    def _read(self) -> Any:
        self._frames += 1
        exposure = CameraConfig(**self._live)
        self.inner.push(exposure, self.pose, dt_s=self.period_s)
        physical = self.inner.read()
        if physical is None:
            raise RuntimeError(f"{self.name!r}: the camera model has no frame yet (a free-running one before its tick)")
        header = Header(stamp=self._frames * self.period_s + self.latency_s, frame_id=f"{self.name}_optical")
        return self._develop(physical, header)

    def _develop(self, physical: RgbdFrame, header: Header) -> Any:
        """The device's frame from the model's linear one: rgb8 colour; depth passes through as 32FC1 metres."""
        color = Image(data=develop_rgb8(physical.color.data), encoding="rgb8", header=header)
        if self.kind == "rgb":
            return color
        depth = Image(data=np.asarray(physical.depth.data, dtype=np.float32), encoding="32FC1", header=header)
        return RgbdFrame(color=color, depth=depth, header=header)

    def camera_info(self) -> CameraInfo:
        info = self.inner.settings()
        frame_id = f"{self.name}_optical"
        if info.header.frame_id == frame_id:
            return info
        return replace(info, header=replace(info.header, frame_id=frame_id))

    def _settings(self) -> CameraConfig:
        return CameraConfig(**self._live, frame_rate=1.0 / self.period_s)

    def _apply(self, changes: dict[str, Any]) -> None:
        if "frame_rate" in changes:
            raise ValueError(f"{self.name!r}: frame_rate is fixed at {1.0 / self.period_s:g} Hz")
        for key, value in changes.items():
            _within(self.name, key, value, self._limits[key])
        if "gain" in changes and changes["gain"] < 0:
            raise ValueError(f"{self.name!r}: gain {changes['gain']} dB is below 0")
        self._live.update(changes)

    def _reset(self) -> None:
        self._live = dict(self._stored)

    def _identify(self) -> dict[str, Any]:
        frame = self.read()
        width, height = self.camera_info().width, self.camera_info().height
        return {"kind": self.kind, "stamp": float(frame.header.stamp), "width": int(width), "height": int(height)}


def __getattr__(name: str) -> Any:
    # WHY kept, warning (2026-12-11, docs/peps/0004): `GenericServo` was this driver's name before the FOC driver type;
    # callers keep working and are told the new name.
    if name == "GenericServo":
        import warnings

        warnings.warn("robot_drivers.generic.GenericServo is GenericFOCDriver now (docs/peps/0004)", DeprecationWarning,
                      stacklevel=2)
        return GenericFOCDriver
    if name == "FirmwareSettings":  # WHY (robot_msgs 0.37, Zach 2026-12-11): settings are configuration.
        import warnings

        warnings.warn("robot_drivers.generic.FirmwareSettings is FirmwareConfig now (robot_msgs 0.37: Settings -> Config)",
                      DeprecationWarning, stacklevel=2)
        return FirmwareConfig
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = ["DEFAULT_KD_NM_S_RAD", "DEFAULT_KP_NM_RAD", "DEFAULT_WATCHDOG_TIMEOUT_S", "FirmwareConfig", "FirmwareState",
           "GenericCamera", "GenericFOCDriver", "IdealLoop", "LatchedCommand", "PdLoop", "configure", "develop_rgb8",
           "latch", "sense", "step"]
