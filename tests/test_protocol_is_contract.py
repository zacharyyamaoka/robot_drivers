"""The protocol is the contract: each part type's `Contract` is derived from its `...Driver` protocol by `@driver_type`,
and the upper-case constants are those derived contracts, equal field by field to what they were hand-written as.

WHY pinned literally (Zach, 2026-12-11: "isn't the protocol literally the contract?"): the snapshot below was captured
from main @ fbd9101 BEFORE the protocols were renamed and decorated, so a derivation that drifts from the hand-written
contract (a settings type, a utility, a page) fails here, not in a downstream like_keras component or RobotDx page.

One deliberate change since the snapshot: the standard utility `reset` is `reboot` (robot_models docs/peps/0016,
RobotDx's action vocabulary: `reboot` restarts the device, `reset` is RobotDx's own recovery ladder).
"""

from __future__ import annotations

import warnings

import pytest

import robot_drivers

# key -> (new protocol, old protocol name, part_type, settings, read, command, utilities, kind, page title, signature)
_STANDARD = ("check_comms", "reboot", "identify")  # WHY reboot: renamed from reset (robot_models PEP 0016)
_READER = ("check_comms", "reboot")
SNAPSHOT = {
    "servo": ("ServoDriver", "robot_drivers.servo:Servo", "servo", "robot_msgs.control.servo_settings:ServoSettings",
              "robot_msgs.control.servo_state:ServoState", "robot_msgs.control.servo_command:ServoCommand", _STANDARD,
              "", "Servo", None),
    "camera/rgb": ("RgbCameraDriver", "robot_drivers.camera:Camera", "camera",
                   "robot_msgs.sensor.camera_settings:CameraSettings", "robot_msgs.sensor.image:Image", None, _STANDARD,
                   "rgb", "Camera", None),
    "camera/rgbd": ("RgbdCameraDriver", "robot_drivers.camera:Camera", "camera",
                    "robot_msgs.sensor.camera_settings:CameraSettings", "robot_msgs.sensor.rgbd_frame:RgbdFrame", None,
                    _STANDARD, "rgbd", "Camera", None),
    "camera/hyperspectral": ("HyperspectralCameraDriver", "robot_drivers.camera:Camera", "camera",
                             "robot_msgs.sensor.camera_settings:CameraSettings", "robot_drivers.camera:SpectralFrame",
                             None, _STANDARD, "hyperspectral", "Camera", None),
    "gripper": ("GripperDriver", "robot_drivers.gripper:Gripper", "gripper", "robot_drivers.gripper:GripperSettings",
                "robot_msgs.sensor.joint_state:JointState", "robot_msgs.control.hw_sequence:GripperCommand", _STANDARD,
                "", None, None),
    "conveyor": ("ConveyorDriver", "robot_drivers.conveyor:Conveyor", "conveyor",
                 "robot_drivers.conveyor:ConveyorSettings", "robot_msgs.sensor.joint_state:JointState",
                 "robot_msgs.control.servo_command:ServoCommand", _STANDARD, "", None, None),
    "encoder": ("EncoderDriver", "robot_drivers.encoder:Encoder", "encoder", "robot_drivers.encoder:EncoderSettings",
                "robot_msgs.sensor.joint_state:JointState", None, _READER, "", None, None),
    "compute": ("ComputeDriver", "robot_drivers.compute:Computer", "compute", "robot_drivers.compute:ComputerSettings",
                "robot_drivers.compute:ComputerState", None, _READER, "", "Computer", None),
    "cpu": ("CpuDriver", "robot_drivers.computer_parts:CpuPart", "cpu", "robot_drivers.computer_parts:CpuSettings",
            "robot_drivers.computer_parts:CpuState", None, _READER, "", "CPU", None),
    "memory": ("MemoryDriver", "robot_drivers.computer_parts:MemoryPart", "memory",
               "robot_drivers.computer_parts:MemorySettings", "robot_drivers.computer_parts:MemoryState", None, _READER,
               "", "Memory", None),
    "gpu": ("GpuDriver", "robot_drivers.computer_parts:GpuPart", "gpu", "robot_drivers.computer_parts:GpuSettings",
            "robot_drivers.computer_parts:GpuState", None, _READER, "", "GPU", None),
    "fan": ("FanDriver", "robot_drivers.computer_parts:FanPart", "fan", "robot_drivers.computer_parts:FanSettings",
            "robot_drivers.computer_parts:FanState", None, _READER, "", "Fan", None),
    "disk": ("DiskDriver", "robot_drivers.computer_parts:DiskPart", "disk", "robot_drivers.computer_parts:DiskSettings",
             "robot_drivers.computer_parts:DiskState", None, _READER, "", "Disk", None),
    "network_interface": ("NetworkInterfaceDriver", "robot_drivers.computer_parts:NetworkInterfacePart",
                          "network_interface", "robot_drivers.computer_parts:NetworkInterfaceSettings",
                          "robot_drivers.computer_parts:NetworkInterfaceState", None, _READER, "", "Network interface",
                          None),
    "can_bus": ("CanBusDriver", "robot_drivers.can_bus:CanBus", "can_bus",
                "robot_msgs.control.can_bus_settings:CanBusSettings", "robot_msgs.control.can_bus_status:CanBusStatus",
                None, _STANDARD, "", "CAN bus", None),
    "switch/light": ("SwitchDriver", "robot_drivers.switch:Switch", "switch", "robot_msgs.control.switch:SwitchSettings",
                     "robot_msgs.control.switch:SwitchState", "robot_msgs.control.switch:SwitchCommand", _STANDARD,
                     "light", "Switch", None),
}


def _name(kind):
    return None if kind is None else f"{kind.__module__}:{kind.__qualname__}"


def _old(path):
    module, name = path.split(":")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)
        return getattr(__import__(module, fromlist=[name]), name)


def test_every_contract_key_is_pinned():
    assert sorted(robot_drivers.CONTRACTS) == sorted(SNAPSHOT)


@pytest.mark.parametrize("key", sorted(SNAPSHOT))
def test_the_constant_is_the_protocols_derived_contract(key):
    protocol_name, old_protocol, part_type, settings, read, command, utilities, kind, page, signature = SNAPSHOT[key]
    protocol = getattr(robot_drivers, protocol_name)
    derived = protocol.__contract__
    constant = robot_drivers.CONTRACTS[key]
    assert derived is constant, f"{key}: CONTRACTS[{key!r}] is not {protocol_name}.__contract__"
    assert derived.protocol is protocol
    assert (derived.part_type, _name(derived.settings_type), _name(derived.read_type), _name(derived.command_type),
            derived.utilities, derived.kind, getattr(derived.page, "title", derived.page), derived.signature) == (
        part_type, settings, read, command, utilities, kind, page, signature)
    assert derived.key == key
    # The old protocol name still imports and is the new protocol (or, for the one-for-all Camera, its shared base).
    old = _old(old_protocol)
    assert old is protocol or old in protocol.__mro__, f"{old_protocol} no longer names {protocol_name} or a base of it"
