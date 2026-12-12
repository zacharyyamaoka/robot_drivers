"""Every in-repo implementation of every part type passes its type's conformance suite, and broken ones fail it.

The suite (robot_drivers.conformance) is the ruler of docs/peps/0005-part-outsides.md: committed before the
contracts and the implementations it judges. Held red: each mutant below breaks one rule of the outside and must fail
exactly the check that names it, so a suite that passes everything cannot pass this file.

Other repos run the same suite on their own implementations (sim2real's twins, a vendor driver): parametrize over
`checks(contract)` with their own `Case`, as here.
"""

from __future__ import annotations

import dataclasses
import math
import threading

import numpy as np
import pytest
from dataclass_values import Value
from robot_msgs.control import HardwareInterface, JointTable, Servo, ServoState
from robot_msgs.robot import RobotConfig
from robot_msgs.sensor import CameraConfig, Image

from robot_drivers import CAMERA_HYPERSPECTRAL, CAMERA_RGB, CAMERA_RGBD, COMPUTE, CONTRACTS, CONVEYOR, ENCODER, GRIPPER, SERVO, Camera, ComputerConfig, Conveyor, ConveyorConfig, Encoder, EncoderConfig, Gripper, GripperConfig, HardwareInterfaceServo, IdealCamera, IdealComputer, IdealConveyor, IdealEncoder, IdealGripper, IdealServo, ServoConveyor, ServoEncoder, ServoGripper, ServoConfig
from robot_models.interfaces import Utility
from robot_drivers.computer_parts import CPU, COMPUTER_PARTS, DISK, FAN, GPU, MEMORY, NETWORK_INTERFACE
from robot_drivers.ideal import IdealCpu, IdealDisk, IdealFan, IdealGpu, IdealMemory, IdealNetworkInterface
from robot_drivers.conformance import Case, checks, run_case
from robot_drivers.can_bus import CAN_BUS, CanBusConfig, IdealCanBus
from robot_drivers.switch import SWITCH_LIGHT, SwitchConfig
from robot_drivers.ideal import IdealSwitch

# ---------------------------------------------------------------------------------------------------- a robot_msgs loopback
# WHY a loopback here (robot_msgs' own test backend, tests/test_hardware_interface_channels.py, rebuilt: robot_msgs ships
# no test backend): the HardwareInterface adapter is judged on a backend that is nothing but robot_msgs' protocol.

KEY = "can#11"


class Loopback:
    simulated = True

    def __init__(self, cfg: LoopbackConfig) -> None:
        self.cfg, self.period_s, self.q, self.t = cfg, cfg.period_s, cfg.initial_rad, 0.0

    def read(self) -> ServoState:
        return ServoState(name=(KEY,), position=np.array([self.q]), velocity=np.zeros(1), effort=np.zeros(1))

    def write(self, command, defines=None) -> None:
        if command.name != (KEY,):
            raise KeyError(f"no servo {command.name}")
        if not math.isnan(float(command.position[0])):
            self.q = float(command.position[0])

    def settings(self) -> dict:
        return {"cap_nm": self.cfg.cap_nm, "period_s": self.period_s}


@dataclasses.dataclass(frozen=True)
class LoopbackConfig:
    period_s: float = 0.01
    cap_nm: float = 4.0
    initial_rad: float = 0.0

    def settings(self) -> dict:
        return {"cap_nm": Value(self.cap_nm, "N.m", low=0.0, high=4.0), "period_s": Value(self.period_s, "s", low=0.0, high=0.25)}

    def build(self, rd, config, parameters=None) -> Loopback:
        return Loopback(self)


CONFIG = RobotConfig.for_hardware("pendulum", JointTable(bus="can", joints={"hinge": Servo(can_id=11)}), {"can": "/dev/null"})


def loopback_servo(**cfg) -> HardwareInterfaceServo:
    return HardwareInterfaceServo(HardwareInterface.from_robot_description(object(), LoopbackConfig(**cfg), config=CONFIG))


# ---------------------------------------------------------------------------------------------------- the cases

CASES = [
    Case("ideal servo", SERVO, lambda: IdealServo("hinge")),
    Case("HardwareInterface servo (robot_msgs loopback)", SERVO, loopback_servo, refused=ServoConfig(max_effort=9.0)),
    Case("ideal rgb camera", CAMERA_RGB, lambda: IdealCamera("front", "rgb")),
    Case("ideal rgbd camera", CAMERA_RGBD, lambda: IdealCamera("wrist", "rgbd")),
    Case("ideal hyperspectral camera", CAMERA_HYPERSPECTRAL, lambda: IdealCamera("line", "hyperspectral")),
    Case("ideal gripper", GRIPPER, lambda: IdealGripper("claw"), refused=GripperConfig(max_effort=1e6)),
    Case("gripper on a servo (loopback)", GRIPPER,
         lambda: ServoGripper(loopback_servo(initial_rad=0.5), name="claw", jaw_reach_m=0.06)),
    Case("ideal conveyor", CONVEYOR, lambda: IdealConveyor("belt"), refused=ConveyorConfig(max_speed=100.0)),
    Case("conveyor on a servo (ideal drum)", CONVEYOR, lambda: ServoConveyor(IdealServo("drum"), name="belt", drum_radius_m=0.1),
         refused=ConveyorConfig(max_speed=100.0)),
    Case("ideal encoder", ENCODER, lambda: IdealEncoder("shaft"), refused=EncoderConfig(filter_bandwidth=1e6)),
    Case("encoder on a servo (loopback)", ENCODER, lambda: ServoEncoder(loopback_servo(), name="shaft"),
         change=EncoderConfig(zero_offset=0.2)),
    Case("ideal computer", COMPUTE, lambda: IdealComputer("host"), refused=ComputerConfig(sample_period=1e6)),
    # a computer's own parts, each its own part type (Zach, 2026-12-10; docs/peps/0010)
    Case("ideal cpu", CPU, lambda: IdealCpu(), refused=CPU.settings_type(sample_period=1e6)),
    Case("ideal memory", MEMORY, lambda: IdealMemory(), refused=MEMORY.settings_type(sample_period=1e6)),
    Case("ideal gpu", GPU, lambda: IdealGpu(), refused=GPU.settings_type(sample_period=1e6)),
    Case("ideal fan", FAN, lambda: IdealFan(), refused=FAN.settings_type(sample_period=1e6)),
    Case("ideal disk", DISK, lambda: IdealDisk(), refused=DISK.settings_type(sample_period=1e6)),
    Case("ideal can bus", CAN_BUS, lambda: IdealCanBus("can0"), refused=CanBusConfig(nominal_bitrate=2e6)),
    Case("ideal network interface", NETWORK_INTERFACE, lambda: IdealNetworkInterface(), refused=NETWORK_INTERFACE.settings_type(sample_period=1e6)),
    Case("ideal switch (light)", SWITCH_LIGHT, lambda: IdealSwitch("lamps"), change=SwitchConfig(watchdog_timeout=10.0),
         refused=SwitchConfig(watchdog_timeout=0.5)),
]
_READ_ONLY = {"compute", *COMPUTER_PARTS}
# WHY these and only these are n/a: an encoder has no harmless way to show itself (RobotDx: no identify) and takes no
# command; a sensor or actuator has no camera_info / zero offset unless it is a camera / an encoder. A computer is read
# only, as an encoder: no command, no identify; so is each of its parts. A CAN bus is a sensor that identifies itself by
# its address (a query), so only identify applies of the three.
NOT_APPLICABLE = {
    "camera_info": {"servo", "gripper", "conveyor", "encoder", "can_bus", "switch", *_READ_ONLY},
    "command": {"camera", "encoder", "can_bus", *_READ_ONLY},
    "identify": {"encoder", *_READ_ONLY},
    "encoder_zero": {"servo", "camera", "gripper", "conveyor", "can_bus", "switch", *_READ_ONLY},
    # WHY (2026-12-12): only a servo and a camera have a Twin protocol (robot_drivers.twin.TWINS) ...
    "twin_model": {"gripper", "conveyor", "encoder", "can_bus", "switch", *_READ_ONLY},
}
# ... and of those cases, one has no model inside: the HardwareInterface servo answers from robot_msgs' loopback.
NOT_A_TWIN = {"HardwareInterface servo (robot_msgs loopback)"}


@pytest.mark.parametrize("check", checks(SERVO), ids=lambda c: c.name)
@pytest.mark.parametrize("case", CASES, ids=lambda c: c.name)
def test_every_in_repo_implementation_conforms(case: Case, check) -> None:
    outcome = next(o for o in run_case(dataclasses.replace(case)) if o.check == check.name)
    not_a_twin = check.name == "twin_model" and case.name in NOT_A_TWIN
    expected = "n/a" if not_a_twin or case.contract.part_type in NOT_APPLICABLE.get(check.name, set()) else "pass"
    assert outcome.result == expected, f"{check.name}: {outcome.result}: {outcome.detail}"


def test_every_contract_has_a_case_and_the_cameras_share_one_outside() -> None:
    assert {case.contract.key for case in CASES} == set(CONTRACTS) | set(COMPUTER_PARTS)  # WHY the union: interfaces.__init__ (peer-owned) does not list the parts yet
    cameras = [CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL]
    # WHY one protocol per kind over one shared outside (docs/peps/0008): each kind's protocol names its frame; every
    # one is a `Camera` (now CameraDriver), the calls they all share.
    assert all(Camera in c.protocol.__mro__ for c in cameras) and len({c.protocol for c in cameras}) == 3
    assert {c.settings_type for c in cameras} == {CameraConfig}
    assert {c.calls for c in cameras} == {CAMERA_RGB.calls} and len({c.read_type for c in cameras}) == 3
    assert {CONVEYOR.protocol, ENCODER.protocol, GRIPPER.protocol} == {Conveyor, Encoder, Gripper}


# ---------------------------------------------------------------------------------------------------- held red: mutants


def _outcomes(case: Case) -> dict[str, str]:
    return {o.check: o.result for o in run_case(case)}


class _NoReset(IdealServo):
    def _reset(self) -> None:  # a reset that keeps the configured values: not a reset
        self._q, self._qd = self._q0, 0.0


class _Laggy(IdealServo):
    def _command(self, command) -> None:  # never moves
        self._t += self.period_s


class _Threaded(IdealCamera):
    def _read(self):
        threading.Thread(target=lambda: threading.Event().wait(2.0), daemon=True).start()
        return super()._read()


class _WrongFrame(IdealCamera):
    def _read(self):
        return Image.from_array(np.zeros((2, 2), dtype=np.float32))  # depth-like 32FC1 from an rgb camera


class _SilentRefusal(IdealGripper):
    def _apply(self, changes) -> None:  # clamps instead of refusing
        if "max_effort" in changes:
            changes = {**changes, "max_effort": min(changes["max_effort"], self.limit_n)}
        super()._apply(changes)


class _NoIdentify(IdealConveyor):
    UTILITIES = tuple(u for u in IdealConveyor.UTILITIES if u.name != "identify")


class _DryRunMoves(IdealServo):
    def run(self, name, *, dry_run=False):
        if dry_run and name == "identify":
            return super().run(name)  # runs it anyway
        return super().run(name, dry_run=dry_run)


class _CommandOnSensor(IdealEncoder):
    def command(self, command) -> None:
        pass


class _ZeroWrongSign(IdealEncoder):
    def _read(self):
        state = super()._read()
        return state.replace(position=np.asarray(state.position) + 2 * self._zero_offset)


class _OverloadedCpu(IdealCpu):
    def _read(self):
        state = super()._read()
        return state.replace(load=state.load * 10.0)  # loads above 100 %


class _OverfullComputer(IdealComputer):
    def _read(self):
        state = super()._read()
        return state.replace(filesystem_used=state.filesystem_total * 2.0)  # used + free above the total


MUTANTS = [
    (Case("reboot keeps settings", SERVO, lambda: _NoReset("hinge")), "reset"),
    (Case("servo that never moves", SERVO, lambda: _Laggy("hinge")), "command"),
    (Case("camera that starts a thread", CAMERA_RGB, lambda: _Threaded("front", "rgb")), "no_threads"),
    (Case("rgb camera with a depth frame", CAMERA_RGB, lambda: _WrongFrame("front", "rgb")), "read"),
    (Case("gripper that clamps a refused setting", GRIPPER, lambda: _SilentRefusal("claw"),
          refused=GripperConfig(max_effort=1e6)), "configure_refuses"),
    (Case("conveyor without identify", CONVEYOR, lambda: _NoIdentify("belt")), "utilities"),
    (Case("dry run that moves", SERVO, lambda: _DryRunMoves("hinge")), "dry_run"),
    (Case("encoder with a command", ENCODER, lambda: _CommandOnSensor("shaft")), "surface"),
    (Case("zero offset with the wrong sign", ENCODER, lambda: _ZeroWrongSign("shaft")), "encoder_zero"),
    (Case("cpu with loads above 100 %", CPU, lambda: _OverloadedCpu(), refused=CPU.settings_type(sample_period=1e6)), "read"),
    (Case("computer with a filesystem fuller than full", COMPUTE, lambda: _OverfullComputer("host"),
          refused=ComputerConfig(sample_period=1e6)), "read"),
]


@pytest.mark.parametrize(("case", "broken"), MUTANTS, ids=[c.name for c, _ in MUTANTS])
def test_a_broken_implementation_fails_the_check_that_names_it(case: Case, broken: str) -> None:
    assert _outcomes(case)[broken] == "fail"


def test_a_utility_descriptor_carries_robotdx_vocabulary() -> None:
    assert Utility("identify", "Identify (wiggle)", "a slow wiggle", "moves").side_effect == "moves"
    with pytest.raises(ValueError):
        Utility("reset", "Restart", "a reboot", "interrupts")  # a standard name keeps its label
    with pytest.raises(ValueError):
        Utility("check_comms", "Check communication", "ask it", "dangerous")  # not a side-effect class


def test_the_suite_never_acts_on_a_real_part() -> None:
    class Real(IdealServo):
        simulated = False

    outcomes = _outcomes(Case("a real servo", SERVO, lambda: Real("hinge")))
    for name in ("command", "configure", "configure_refuses", "reset", "identify"):
        assert outcomes[name] == "n/a", (name, outcomes[name])


def test_servo_config_is_robot_msgs_message_so_they_have_a_wire_layout() -> None:
    # WHY (robotparts PEP 0010 §6 `component.wire`): a servo's settings/configure ports carry the contract's settings type,
    # and only a robot_msgs message has a wire layout the like_keras DataRecorder can record.
    from robot_msgs import Msg
    from robot_msgs.control import ServoConfig as MsgServoSettings

    assert ServoConfig is MsgServoSettings and SERVO.settings_type is MsgServoSettings and issubclass(ServoConfig, Msg)
    servo = IdealServo("hinge")
    read_back = servo.configure(ServoConfig(max_effort=2.0))
    assert isinstance(read_back, MsgServoSettings) and read_back.max_effort == 2.0
    assert type(read_back).from_dict(read_back.to_dict()) == read_back
    with pytest.raises(ValueError, match="must be finite and > 0"):
        ServoConfig(max_velocity=0.0)
