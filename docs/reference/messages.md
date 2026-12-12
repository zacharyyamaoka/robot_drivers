# Messages

The robot_msgs types the driver types read, command and configure with, and robot_models' utility vocabulary, rendered
from the installed packages so every type in a protocol's signature is a link (`signature_crossrefs`). WHY here: neither
robot_msgs nor robot_models publishes an `objects.inv` yet; once one does, link it under mkdocstrings `inventories:` in
mkdocs.yml and drop its entries from this page. `tests/test_docs_clickable_types.py` fails when a driver type names a
robot_msgs type this page lacks.

## Servo

::: robot_msgs.control.ServoState

::: robot_msgs.control.ServoCommand

::: robot_msgs.control.ServoConfig

## Joints, grippers, conveyors, encoders

::: robot_msgs.sensor.JointState

::: robot_msgs.control.GripperCommand

## Cameras

::: robot_msgs.sensor.Image

::: robot_msgs.sensor.RgbdFrame

::: robot_msgs.sensor.CameraConfig

## CAN bus

::: robot_msgs.control.CanBusStatus

::: robot_msgs.control.CanBusConfig

## Switch

::: robot_msgs.control.SwitchState

::: robot_msgs.control.SwitchCommand

::: robot_msgs.control.SwitchConfig

## Utilities

::: robot_models.interfaces.core.Utility

::: robot_models.interfaces.core.UtilityResult
