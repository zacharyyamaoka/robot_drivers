# Wrap a driver as a component

The wrapping lives in robot_components (2026-12-11, docs/peps/0001 amendment): robot_drivers is plain Python, and
`robot_drivers.component` is a deprecated shim over `robot_components.component`. Needs robot_components installed
(`pip install 'robot-drivers[component]'` brings it and like_keras).

```python
import numpy as np
from robot_msgs.control import ServoCommand

from robot_drivers import GenericServoDriver
from robot_components import component

servo = component(GenericServoDriver("hinge"))
out = servo.update(set_state=ServoCommand(name=("hinge",), position=np.array([0.05])))
print(type(servo).__name__, out.current_state.name, out.diagnostics.level)
```

```text
ServoComponent ('hinge',) ok
```

`component` picks robot_components' class for the driver's part type (`ServoComponent`, `CameraComponent`,
`RgbdCameraComponent`, `ConveyorComponent`, `SwitchComponent`, `CanBusComponent`, ...); a type without one yet
(gripper, encoder, compute, ...) gets robot_components.hardware's generated `part_component`. Nothing is
re-implemented here.
```mermaid
flowchart LR
  driver[A driver: GenericServoDriver] --> component[robot_components.component]
  component --> wrapped[ServoComponent]
  command([set_state: ServoCommand]) --> wrapped
  wrapped --> out([current_state and diagnostics])
```

