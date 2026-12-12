"""Every robot part type gets three things: a protocol, a generic driver, and the tests (docs/peps/0008).

    from robot_drivers import GenericServoDriver, ServoDriver, check

    servo = GenericServoDriver("hinge")
    isinstance(servo, ServoDriver)                           # True: the protocol is the whole contract
    servo.read()                                             # ServoState
    servo.identify()                                         # UtilityResult: Identify (wiggle), = servo.run("identify")
    print(check(ServoDriver, lambda: GenericServoDriver("hinge")))   # ServoDriver: 15 pass, 0 fail

| protocol | read() | command() | settings | utilities |
|---|---|---|---|---|
| ServoDriver | ServoState | ServoCommand | ServoConfig | check_comms, reboot, identify (wiggle) |
| RgbCameraDriver / RgbdCameraDriver / HyperspectralCameraDriver | Image / RgbdFrame / SpectralFrame (+ camera_info()) | none | robot_msgs CameraConfig | check_comms, reboot, identify (snapshot) |
| GripperDriver | JointState (width m, force N) | GripperCommand | GripperConfig | check_comms, reboot, identify (twitch) |
| ConveyorDriver | JointState (travel m, speed m/s) | ServoCommand (velocity m/s) | ConveyorConfig | check_comms, reboot, identify (jog) |
| EncoderDriver | JointState (angle rad) | none | EncoderConfig | check_comms, reboot |
| ComputeDriver | ComputerState | none | ComputerConfig | check_comms, reboot |
| CpuDriver / MemoryDriver / GpuDriver / FanDriver / DiskDriver / NetworkInterfaceDriver | their *State | none | their *Config | check_comms, reboot |
| CanBusDriver | robot_msgs CanBusStatus | none | robot_msgs CanBusConfig | check_comms, reboot, identify (address) |
| SwitchDriver (kind light) | robot_msgs SwitchState (on) | robot_msgs SwitchCommand (on/off) | robot_msgs SwitchConfig | check_comms, reboot, identify (flash) |

Every part also answers `status()`, `diagnostics()`, `utilities()`, `run(name, dry_run=False)` and `close()`; each
utility is also a method of its own (`driver.reboot()`). The stock driver of each is `Generic<Type>Driver`. A twin
(`ServoTwin`, `CameraTwin`: robot_drivers.twin) is a driver of that type whose inside is a robot_models model, `model`;
every stock servo and camera driver is one.

Optional utilities (docs/peps/0009), offered by a driver that can and judged by the suite when offered: `startup` and
`open_console` on every type, the servo's `clear_faults` / `set_zero`, the CAN bus's `scan_ids` / `stop_all`.

WHY a package of its own (Zach, 2026-12-10): "I am proposing a new robot_drivers package. we use the types from robot
models ... we just make different protocols for the drivers and the acceptance tests for each of them ... anything that
implements the protocol we can test it via the same thing!" So robot_drivers imports robot_models (the shared contract
vocabulary in `robot_models.interfaces.core`, the inner contracts JOINT_MODEL / CAMERA_MODEL and the models), never the
reverse. WHY the protocol is the contract (Zach, 2026-12-11: "isn't the protocol literally the contract?"): each
`...Driver` protocol carries its description as `__contract__` (`@driver_type`); `describe(ServoDriver)` returns it, a
`DriverDescription` (robot_models' `Contract` record: "just serializing the protocol as raw data", Zach 2026-12-11).
The upper-case constants (SERVO, CAMERA_RGBD, ...) are those derived descriptions, kept for the code that reads one.
The old names (Servo, Camera, IdealServo, Contract, ...) still import, with a DeprecationWarning.
"""

from robot_models.interfaces.core import (
    PART_CALLS,
    SIDE_EFFECTS,
    STANDARD_TITLES,
    Part,
    Utility,
    UtilityResult,
    finite_or_none,
    same_value,
    settings_changes,
    settings_values,
)

# isort: split
from robot_drivers.driver_type import (
    COMMON_UTILITIES,
    DriverDescription,
    contract,
    describe,
    driver_type,
    optional_utilities_of,
    utilities_of,
    utility,
)
from robot_drivers.utilities import Console, StandardUtilities, auto_startup

# isort: split
from robot_drivers.camera import (
    CAMERA_DRIVERS,
    CAMERA_FRAMES,
    CAMERA_HYPERSPECTRAL,
    CAMERA_RGB,
    CAMERA_RGBD,
    CameraDriver,
    HyperspectralCameraDriver,
    RgbCameraDriver,
    RgbdCameraDriver,
    RgbdFrame,
    SpectralFrame,
)
from robot_drivers.can_bus import CAN_BUS, CanBusDriver, GenericCanBusDriver
from robot_drivers.compute import COMPUTE, ComputeDriver, ComputerConfig, ComputerState, ReaderConfig
from robot_drivers.computer_parts import (
    COMPUTER_PARTS,
    CPU,
    DISK,
    FAN,
    GPU,
    MEMORY,
    NETWORK_INTERFACE,
    CpuDriver,
    DiskDriver,
    FanDriver,
    GpuDriver,
    MemoryDriver,
    NetworkInterfaceDriver,
)
from robot_drivers.conveyor import CONVEYOR, ConveyorDriver, ConveyorConfig
from robot_drivers.encoder import ENCODER, EncoderDriver, EncoderConfig
from robot_drivers.gripper import GRIPPER, GripperDriver, GripperConfig
from robot_drivers.servo import SERVO, ServoDriver, ServoConfig
from robot_drivers.switch import SWITCH_KINDS, SWITCH_LIGHT, SwitchDriver, SwitchConfig

CONTRACTS: dict[str, DriverDescription] = {c.key: c for c in (SERVO, CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL, GRIPPER, CONVEYOR, ENCODER, COMPUTE, CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE, CAN_BUS, SWITCH_LIGHT)}
"""Every part outside by key: ``servo``, ``camera/rgb``, ``camera/rgbd``, ``camera/hyperspectral``, ``gripper``,
``conveyor``, ``encoder``, ``compute`` and the computer's own parts ``cpu``, ``memory``, ``gpu``, ``fan``, ``disk``,
``network_interface``; ``can_bus``, a CAN adapter's bus; ``switch/light``, a relay-switched light (docs/peps/0003). Each
is its protocol's ``__contract__``. The inner seams (JOINT_MODEL, CAMERA_MODEL) are robot_models' ``INNER_CONTRACTS``."""

DRIVER_DESCRIPTIONS = CONTRACTS
"""Every driver type's description by key (the same dict as CONTRACTS, its name before the description rename)."""

DRIVER_TYPES: dict[str, type] = {key: c.protocol for key, c in CONTRACTS.items()}
"""Every driver type (protocol) by contract key."""

# isort: split
# WHY after the contracts: the base (robot_models'), the generic driver, the stock drivers and the adapters implement them.
from robot_models.interfaces.base import ActuatorBase, PartBase
# WHY the generic firmware before the stock drivers: they are it, over the M0 models (robot_models docs/peps/0012)
from robot_drivers.generic import GenericCamera, GenericFOCDriver
from robot_drivers.twin import TWINS, CameraTwin, ServoTwin
from robot_drivers.foc import FocDriver, model_slot
from robot_drivers.ideal import (
    GenericCameraDriver,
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
    GenericServoDriver,
    GenericSwitchDriver,
)
from robot_drivers.adapters import (
    HardwareInterfaceCamera,
    HardwareInterfaceServo,
    ServoConveyor,
    ServoEncoder,
    ServoGripper,
)
from robot_drivers.triggered_camera import TaggedFrame, TriggeredCamera
from robot_drivers.report import Report, check

__all__ = [
    # the three things: protocols, stock drivers, tests
    "ServoDriver", "GripperDriver", "ConveyorDriver", "EncoderDriver", "ComputeDriver", "CanBusDriver", "SwitchDriver",
    "CameraDriver", "RgbCameraDriver", "RgbdCameraDriver", "HyperspectralCameraDriver",
    "CpuDriver", "MemoryDriver", "GpuDriver", "FanDriver", "DiskDriver", "NetworkInterfaceDriver", "FocDriver",
    "ServoTwin", "CameraTwin", "TWINS",
    "GenericServoDriver", "GenericGripperDriver", "GenericConveyorDriver", "GenericEncoderDriver",
    "GenericCameraDriver", "GenericRgbCameraDriver", "GenericRgbdCameraDriver", "GenericHyperspectralCameraDriver",
    "GenericComputeDriver", "GenericCpuDriver", "GenericMemoryDriver", "GenericGpuDriver", "GenericFanDriver",
    "GenericDiskDriver", "GenericNetworkInterfaceDriver", "GenericCanBusDriver", "GenericSwitchDriver",
    "GenericFOCDriver", "GenericCamera",
    "check", "Report", "driver_type", "utility", "utilities_of", "optional_utilities_of", "COMMON_UTILITIES",
    "Console", "StandardUtilities", "auto_startup", "describe", "DriverDescription", "contract",
    "DRIVER_TYPES", "DRIVER_DESCRIPTIONS",
    # messages, settings and the shared vocabulary
    "CAMERA_DRIVERS", "CAMERA_FRAMES", "ComputerConfig", "ComputerState", "ConveyorConfig", "EncoderConfig",
    "GripperConfig", "ReaderConfig", "RgbdFrame", "ServoConfig", "SpectralFrame", "SwitchConfig", "SWITCH_KINDS",
    "PART_CALLS", "Part", "SIDE_EFFECTS", "STANDARD_TITLES", "Utility", "UtilityResult", "finite_or_none",
    "same_value", "settings_changes", "settings_values", "ActuatorBase", "PartBase", "model_slot",
    # adapters
    "HardwareInterfaceCamera", "HardwareInterfaceServo", "ServoConveyor", "ServoEncoder", "ServoGripper", "TaggedFrame",
    "TriggeredCamera",
    # the derived contracts, kept for the code that reads a Contract
    "CONTRACTS", "SERVO", "CAMERA_RGB", "CAMERA_RGBD", "CAMERA_HYPERSPECTRAL", "GRIPPER", "CONVEYOR", "ENCODER", "COMPUTE",
    "COMPUTER_PARTS", "CPU", "MEMORY", "GPU", "FAN", "DISK", "NETWORK_INTERFACE", "CAN_BUS", "SWITCH_LIGHT",
]

_RENAMED: dict[str, str] = {
    "Servo": "ServoDriver", "Camera": "CameraDriver", "RgbCamera": "RgbCameraDriver", "RgbdCamera": "RgbdCameraDriver",
    "HyperspectralCamera": "HyperspectralCameraDriver", "Gripper": "GripperDriver", "Conveyor": "ConveyorDriver",
    "Encoder": "EncoderDriver", "Computer": "ComputeDriver", "Switch": "SwitchDriver", "CanBus": "CanBusDriver",
    "IdealServo": "GenericServoDriver", "IdealCamera": "GenericCameraDriver", "IdealGripper": "GenericGripperDriver",
    "IdealConveyor": "GenericConveyorDriver", "IdealEncoder": "GenericEncoderDriver",
    "IdealComputer": "GenericComputeDriver", "IdealCpu": "GenericCpuDriver", "IdealMemory": "GenericMemoryDriver",
    "IdealGpu": "GenericGpuDriver", "IdealFan": "GenericFanDriver", "IdealDisk": "GenericDiskDriver",
    "IdealNetworkInterface": "GenericNetworkInterfaceDriver", "IdealSwitch": "GenericSwitchDriver",
    "IdealCanBus": "GenericCanBusDriver",
    # WHY (2026-12-11, docs/peps/0004): `GenericServo` is `GenericFOCDriver` now.
    "GenericServo": "GenericFOCDriver",
    # WHY (robot_msgs 0.37, Zach 2026-12-11: "settings are just configuration"): every *Settings is *Config now.
    "ComputerSettings": "ComputerConfig", "ConveyorSettings": "ConveyorConfig", "EncoderSettings": "EncoderConfig",
    "GripperSettings": "GripperConfig", "ReaderSettings": "ReaderConfig", "ServoSettings": "ServoConfig",
    "SwitchSettings": "SwitchConfig",
    # WHY (Zach, 2026-12-11: the Contract is "just serializing the protocol as raw data"): a driver type's description.
    "Contract": "DriverDescription",
}


def __getattr__(name: str):
    # WHY (docs/peps/0008): every old public name still imports, warning with its new one, so no downstream repo breaks.
    new = _RENAMED.get(name)
    if new is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    import warnings

    note = ("docs/peps/0004" if name == "GenericServo" else
            "robot_msgs 0.37: Settings -> Config" if name.endswith("Settings") else "docs/peps/0008")
    warnings.warn(f"robot_drivers.{name} is {new} now ({note})", DeprecationWarning, stacklevel=2)
    return globals()[new]
