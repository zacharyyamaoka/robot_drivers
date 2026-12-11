"""The OUTSIDE of every robot part: one protocol per part type, the stock generic driver behind it, and the shared driver
acceptance ladder D0-D4 (docs/peps/0001-robot-drivers-owns-the-outside.md).

    from robot_drivers import IdealCamera, IdealServo, ServoSettings
    from robot_msgs.sensor import CameraSettings

    servo = IdealServo("hinge")
    state = servo.read()                                    # ServoState
    servo.configure(ServoSettings(max_effort=2.0))          # the settings as they read back
    servo.run("identify")                                   # UtilityResult: Identify (wiggle)

    camera = IdealCamera("front", "rgbd")                   # "rgb" / "rgbd" / "hyperspectral": the same calls
    frame = camera.read()                                   # RgbdFrame (two robot_msgs Images)
    camera.configure(CameraSettings(exposure_time=0.002))   # a sensor takes settings, never a command

| type | read() | command() | settings | utilities |
|---|---|---|---|---|
| servo | ServoState | ServoCommand | ServoSettings | check_comms, reset, identify (wiggle) |
| camera | Image / RgbdFrame / SpectralFrame (+ camera_info()) | none | robot_msgs CameraSettings | check_comms, reset, identify (snapshot) |
| gripper | JointState (width m, force N) | GripperCommand | GripperSettings | check_comms, reset, identify (twitch) |
| conveyor | JointState (travel m, speed m/s) | ServoCommand (velocity m/s) | ConveyorSettings | check_comms, reset, identify (jog) |
| encoder | JointState (angle rad) | none | EncoderSettings | check_comms, reset |
| compute | ComputerState (name, board, uptime, load_average, clock, filesystems) | none | ComputerSettings | check_comms, reset |
| cpu / memory / gpu / fan / disk / network_interface | their *State | none | their *Settings | check_comms, reset |
| can_bus | robot_msgs CanBusStatus | none | robot_msgs CanBusSettings | check_comms, reset, identify (address) |
| switch (kind light) | robot_msgs SwitchState (on) | robot_msgs SwitchCommand (on/off) | robot_msgs SwitchSettings (watchdog s, 0 = latched) | check_comms, reset, identify (flash) |

Every part also answers `status()`, `diagnostics()`, `utilities()`, `run(name, dry_run=False)` and `close()`.

WHY a package of its own (Zach, 2026-12-10): "I am proposing a new robot_drivers package. we use the types from robot
models ... we just make different protocols for the drivers and the acceptance tests for each of them ... anything that
implements the protocol we can test it via the same thing!" So robot_drivers imports robot_models (the shared contract
vocabulary in `robot_models.interfaces.core`, the inner contracts JOINT_MODEL / CAMERA_MODEL and the models), never the
reverse. The rulers: `robot_drivers.conformance` (one suite per part type), `robot_drivers.driver_rulers` (D2 and the
inner seam, inherited by every driver) and `robot_drivers.ladder` (the D0-D4 levels).
"""

from robot_models.interfaces.core import (
    PART_CALLS,
    SIDE_EFFECTS,
    STANDARD_TITLES,
    Contract,
    Part,
    Utility,
    UtilityResult,
    finite_or_none,
    same_value,
    settings_changes,
    settings_values,
)

# isort: split
from robot_drivers.camera import (
    CAMERA_FRAMES,
    CAMERA_HYPERSPECTRAL,
    CAMERA_RGB,
    CAMERA_RGBD,
    Camera,
    HyperspectralCamera,
    RgbCamera,
    RgbdCamera,
    RgbdFrame,
    SpectralFrame,
)
from robot_drivers.can_bus import CAN_BUS
from robot_drivers.compute import COMPUTE, Computer, ComputerSettings, ComputerState, ReaderSettings
from robot_drivers.computer_parts import COMPUTER_PARTS, CPU, DISK, FAN, GPU, MEMORY, NETWORK_INTERFACE
from robot_drivers.conveyor import CONVEYOR, Conveyor, ConveyorSettings
from robot_drivers.encoder import ENCODER, Encoder, EncoderSettings
from robot_drivers.gripper import GRIPPER, Gripper, GripperSettings
from robot_drivers.servo import SERVO, Servo, ServoSettings
from robot_drivers.switch import SWITCH_KINDS, SWITCH_LIGHT, Switch, SwitchSettings

CONTRACTS: dict[str, Contract] = {c.key: c for c in (SERVO, CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL, GRIPPER, CONVEYOR, ENCODER, COMPUTE, CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE, CAN_BUS, SWITCH_LIGHT)}
"""Every part outside by key: ``servo``, ``camera/rgb``, ``camera/rgbd``, ``camera/hyperspectral``, ``gripper``,
``conveyor``, ``encoder``, ``compute`` and the computer's own parts ``cpu``, ``memory``, ``gpu``, ``fan``, ``disk``,
``network_interface``; ``can_bus``, a CAN adapter's bus; ``switch/light``, a relay-switched light (docs/peps/0003). The inner seams (JOINT_MODEL, CAMERA_MODEL) are robot_models'
``INNER_CONTRACTS``, not here."""

# isort: split
# WHY after the contracts: the base (robot_models'), the generic driver, the ideal parts and the adapters implement them.
from robot_models.interfaces.base import ActuatorBase, PartBase
# WHY the generic driver before the ideal parts: they are it, over the M0 models (robot_models docs/peps/0012)
from robot_drivers.generic import GenericCamera, GenericFOCDriver
from robot_drivers.foc import FocDriver, model_slot
from robot_drivers.ideal import (
    IdealCamera,
    IdealComputer,
    IdealConveyor,
    IdealCpu,
    IdealDisk,
    IdealEncoder,
    IdealFan,
    IdealGpu,
    IdealGripper,
    IdealMemory,
    IdealNetworkInterface,
    IdealServo,
    IdealSwitch,
)
from robot_drivers.adapters import (
    HardwareInterfaceCamera,
    HardwareInterfaceServo,
    ServoConveyor,
    ServoEncoder,
    ServoGripper,
)
from robot_drivers.triggered_camera import TaggedFrame, TriggeredCamera

__all__ = [
    "ActuatorBase", "CAMERA_FRAMES", "CAMERA_HYPERSPECTRAL", "CAMERA_RGB", "CAMERA_RGBD", "CONTRACTS", "CONVEYOR", "Camera",
    "Contract", "Conveyor", "ConveyorSettings", "ENCODER", "Encoder", "EncoderSettings", "GRIPPER", "Gripper",
    "GripperSettings", "HardwareInterfaceCamera", "HardwareInterfaceServo", "HyperspectralCamera", "IdealCamera",
    "IdealConveyor", "IdealEncoder", "IdealGripper", "IdealServo", "PART_CALLS", "Part", "PartBase", "RgbCamera",
    "RgbdCamera", "RgbdFrame", "SERVO", "SIDE_EFFECTS", "STANDARD_TITLES", "Servo", "ServoConveyor", "ServoEncoder",
    "ServoGripper", "ServoSettings", "SpectralFrame", "TaggedFrame", "TriggeredCamera", "Utility", "UtilityResult",
    "finite_or_none", "same_value", "settings_changes", "settings_values",
    "CAN_BUS",
    "COMPUTE", "Computer", "ComputerSettings", "ComputerState", "IdealComputer", "ReaderSettings",
    "COMPUTER_PARTS", "CPU", "MEMORY", "GPU", "FAN", "DISK", "NETWORK_INTERFACE",
    "IdealCpu", "IdealMemory", "IdealGpu", "IdealFan", "IdealDisk", "IdealNetworkInterface",
    "GenericCamera", "GenericFOCDriver", "FocDriver", "model_slot",
    "IdealSwitch", "SWITCH_KINDS", "SWITCH_LIGHT", "Switch", "SwitchSettings",
]


def __getattr__(name: str):
    # WHY (2026-12-11, docs/peps/0004): `GenericServo` is `GenericFOCDriver` now; the old name still imports, warning.
    if name == "GenericServo":
        import warnings

        warnings.warn("robot_drivers.GenericServo is GenericFOCDriver now (docs/peps/0004)", DeprecationWarning,
                      stacklevel=2)
        return GenericFOCDriver
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
