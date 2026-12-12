"""The new surface (docs/peps/0008): `@driver_type` / `@utility` derive the Contract from the protocol body, every stock
driver and adapter is an instance of its protocol (utility methods included), `check()` judges any driver in one
call, `DriverTests` runs the rulers from class fields, and every old name still imports with a DeprecationWarning."""

from __future__ import annotations

import math
import warnings
from typing import Protocol, runtime_checkable

import numpy as np
import pytest
from robot_msgs.control import ServoCommand, ServoConfig, ServoState

import robot_drivers
from robot_drivers import (
    CONTRACTS,
    CameraDriver,
    FocDriver,
    GenericFOCDriver,
    GenericServoDriver,
    Part,
    Report,
    ServoDriver,
    UtilityResult,
    check,
    driver_type,
    utilities_of,
    utility,
)

# ---------------------------------------------------------------------------------------------------- derivation


def test_the_utility_tuple_is_derived_from_the_decorated_methods():
    assert tuple(u.name for u in utilities_of(ServoDriver)) == ServoDriver.__contract__.utilities
    assert robot_drivers.servo.UTILITIES == utilities_of(ServoDriver)
    identify = utilities_of(ServoDriver)[-1]
    assert (identify.title, identify.side_effect) == ("Identify (wiggle)", "moves")


def test_the_contract_is_never_a_member_a_driver_must_carry():
    assert "__contract__" not in ServoDriver.__protocol_attrs__
    assert "__contract__" not in FocDriver.__protocol_attrs__  # a protocol extending a driver type
    assert {"check_comms", "reboot", "identify"} <= ServoDriver.__protocol_attrs__  # the utilities ARE members


def test_a_protocol_extending_a_driver_type_still_matches_its_drivers():
    servo = GenericFOCDriver("hinge", model=GenericServoDriver("inner").inner.model)
    assert isinstance(servo, FocDriver) and isinstance(servo, ServoDriver)


def test_a_utility_must_return_utility_result_and_a_read_must_be_concrete():
    with pytest.raises(TypeError, match="UtilityResult"):
        @driver_type("servo")
        @runtime_checkable
        class _BadUtility(Part, Protocol):
            def read(self) -> ServoState: ...

            def settings(self) -> ServoConfig: ...

            @utility(title="Check communication", effect="query", summary="read once")
            def check_comms(self) -> None: ...

    with pytest.raises(TypeError, match="concrete type"):
        @driver_type("camera", kind="rgb")
        @runtime_checkable
        class _Generic(CameraDriver, Protocol):  # read() -> a TypeVar: the kind's frame is unsaid
            pass


def test_a_bad_utility_is_refused_where_the_protocol_is_written():
    def check_comms(self) -> UtilityResult: ...

    with pytest.raises(ValueError, match="side effect"):
        utility(title="Check communication", effect="explodes", summary="x")(check_comms)


# ---------------------------------------------------------------------------------------------------- every implementation


def _implementations():
    from robot_msgs.sensor import CameraInfo

    from robot_drivers import (
        GenericCanBusDriver,
        GenericComputeDriver,
        GenericConveyorDriver,
        GenericCpuDriver,
        GenericDiskDriver,
        GenericEncoderDriver,
        GenericFanDriver,
        GenericGpuDriver,
        GenericGripperDriver,
        GenericHyperspectralCameraDriver,
        GenericMemoryDriver,
        GenericNetworkInterfaceDriver,
        GenericRgbCameraDriver,
        GenericRgbdCameraDriver,
        GenericSwitchDriver,
        ServoConveyor,
        ServoEncoder,
        ServoGripper,
        TriggeredCamera,
    )

    del CameraInfo
    return {
        "servo": [lambda: GenericServoDriver("hinge")],
        "camera/rgb": [lambda: GenericRgbCameraDriver("front"), lambda: TriggeredCamera(GenericRgbCameraDriver("front"))],
        "camera/rgbd": [lambda: GenericRgbdCameraDriver("front")],
        "camera/hyperspectral": [lambda: GenericHyperspectralCameraDriver("line")],
        "gripper": [lambda: GenericGripperDriver("claw"),
                    lambda: ServoGripper(GenericServoDriver("jaw"), name="claw", jaw_reach_m=0.01)],
        "conveyor": [lambda: GenericConveyorDriver("belt"),
                     lambda: ServoConveyor(GenericServoDriver("drum"), name="belt", drum_radius_m=0.05)],
        "encoder": [lambda: GenericEncoderDriver("shaft"), lambda: ServoEncoder(GenericServoDriver("s"), name="shaft")],
        "compute": [lambda: GenericComputeDriver("host")],
        "cpu": [lambda: GenericCpuDriver("cpu")],
        "memory": [lambda: GenericMemoryDriver("ram")],
        "gpu": [lambda: GenericGpuDriver("gpu")],
        "fan": [lambda: GenericFanDriver("fan")],
        "disk": [lambda: GenericDiskDriver("nvme")],
        "network_interface": [lambda: GenericNetworkInterfaceDriver("eth0")],
        "can_bus": [lambda: GenericCanBusDriver("can0")],
        "switch/light": [lambda: GenericSwitchDriver("lamps", "light")],
    }


@pytest.mark.parametrize("key", sorted(CONTRACTS))
def test_every_stock_driver_and_adapter_is_its_protocol_utilities_included(key):
    protocol = CONTRACTS[key].protocol
    for make in _implementations()[key]:
        driver = make()
        assert isinstance(driver, protocol), f"{type(driver).__name__} is not a {protocol.__name__}"
        for name in CONTRACTS[key].utilities:
            result = getattr(driver, name)()
            assert isinstance(result, UtilityResult) and result.name == name, (type(driver).__name__, name, result)


def test_run_reset_still_reboots_with_a_warning():
    # WHY: RobotDx, the components and every driver repo call run("reset") today (robot_models PEP 0016 keeps the alias)
    servo = GenericServoDriver("hinge")
    with pytest.warns(DeprecationWarning, match="reboot"):
        result = servo.run("reset")
    assert result.ok and result.name == "reboot"


def test_a_utility_method_takes_the_same_path_as_run():
    servo = GenericServoDriver("hinge")
    servo.close()
    assert servo.identify().ok is False  # refused on a closed part, as run("identify") is
    assert servo.reboot().ok is True and servo.status() != "offline"  # and reboot reopens it, as run("reboot") does


# ---------------------------------------------------------------------------------------------------- check()


def test_check_passes_the_stock_driver_with_one_line():
    report = check(ServoDriver, lambda: GenericServoDriver("hinge"))
    assert str(report) == "ServoDriver: 16 pass, 0 fail" and report.ok and report.failed == []
    assert {name for name, _ in report.na} == {"camera_info", "encoder_zero"}


def test_check_fails_a_driver_that_ignores_its_commands():
    class LazyServo(GenericServoDriver):
        def command(self, command):
            pass

    report = check(ServoDriver, lambda: LazyServo("hinge"))
    # WHY two since 2026-12-12: the model inside a lazy twin does not move either (twin_model).
    assert not report and str(report) == "ServoDriver: 14 pass, 2 fail"
    assert [name for name, _ in report.failed] == ["command", "twin_model"]


def test_check_refuses_a_class_that_is_not_a_driver_type():
    with pytest.raises(TypeError, match="not a driver type"):
        check(Part, lambda: GenericServoDriver("hinge"))
    assert isinstance(check(ServoDriver, lambda: GenericServoDriver("h")), Report)


# ---------------------------------------------------------------------------------------------------- the servo's model slot


def test_generic_servo_driver_swaps_its_physics_with_model():
    from robot_models.actuators.servo.joint_models import joint_model_of
    from robot_models import IntegratedServo

    joint = joint_model_of(IntegratedServo.m0.ideal(output_inertia=0.01, gear_ratio=1.0))
    servo = GenericServoDriver("hinge", model=joint, period_s=0.001)
    assert isinstance(servo, FocDriver) and servo.model is joint
    target = ServoCommand(name=("hinge",), position=np.array([0.2]))
    for _ in range(3000):
        servo.command(target)
    assert math.isclose(float(servo.read().position[0]), 0.2, abs_tol=0.01)
    with pytest.raises(ValueError, match="model= is the physics"):
        GenericServoDriver("hinge", model=joint, initial_rad=0.1)


# ---------------------------------------------------------------------------------------------------- old names


OLD_NAMES = ["Servo", "Camera", "RgbCamera", "RgbdCamera", "HyperspectralCamera", "Gripper", "Conveyor", "Encoder",
             "Computer", "Switch", "CanBus", "IdealServo", "IdealCamera", "IdealGripper", "IdealConveyor", "IdealEncoder",
             "IdealComputer", "IdealCpu", "IdealMemory", "IdealGpu", "IdealFan", "IdealDisk", "IdealNetworkInterface",
             "IdealSwitch", "IdealCanBus", "GenericServo"]


@pytest.mark.parametrize("old", OLD_NAMES)
def test_every_old_name_still_imports_and_warns(old):
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        value = getattr(robot_drivers, old)
    assert isinstance(value, type)
    assert any(issubclass(w.category, DeprecationWarning) and old in str(w.message) for w in caught)


def test_old_names_still_work_as_before():
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)
        from robot_drivers import SERVO, IdealCamera, IdealServo
        from robot_drivers.computer_parts import CpuPart
        from robot_drivers.conformance import Case, run_case

    camera = IdealCamera("front", "rgbd")
    assert camera.kind == "rgbd" and isinstance(camera, robot_drivers.RgbdCameraDriver)
    results = [outcome.result for outcome in run_case(Case("ideal servo", SERVO, make=lambda: IdealServo("hinge")))]
    assert (results.count("pass"), results.count("fail")) == (16, 0)
    assert CpuPart is robot_drivers.CpuDriver
