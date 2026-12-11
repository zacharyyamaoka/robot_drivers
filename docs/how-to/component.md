# Wrap a driver as a component

Needs the `component` extra: `pip install 'robot-drivers[component]'` (robot_components and like_keras under it).

```python
import numpy as np
from robot_msgs.control import ServoCommand

from robot_drivers import IdealServo
from robot_drivers.component import component

servo = component(IdealServo("hinge"))
out = servo.update(set_state=ServoCommand(name=("hinge",), position=np.array([0.05])))
print(type(servo).__name__, out.current_state.name, out.diagnostics.level)
```

`component` picks robot_components' class for the driver's part type (`ServoComponent`, `CameraComponent`,
`RgbdCameraComponent`); a type without one yet (gripper, conveyor, compute, ...) gets like_keras' generated
`part_component`. Nothing is re-implemented here.
