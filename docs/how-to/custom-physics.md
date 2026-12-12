# Use a custom physics model

**Goal:** the stock servo, but over physics you choose: a rung of robot_models' servo ladder, one of its joint
models, or a model you write. `GenericServoDriver` is `GenericFOCDriver` (the textbook FOC firmware) with
robot_models' ideal M0 joint plugged into its model slot by default; `parameters=` and `model=` swap what is in the
slot. The protocol and the suite do not change.

![The same ServoCommand on three physics models](../gallery/images/mkd_glr_plot_02_servo_step_response_001.png)

*From the gallery: [one protocol, three physics](../gallery/plot_02_servo_step_response.md).*

## A higher rung of the servo ladder

`parameters=` takes a rung's Model from robot_models' `IntegratedServo` ladder. The driver keeps its ideal drive
(which knows only the inertia), so the rung's friction shows in the motion:

```python
import numpy as np
from robot_models import IntegratedServo
from robot_msgs.control import ServoCommand

from robot_drivers import GenericServoDriver, ServoDriver, check


def step(servo, target=0.5, ticks=50):
    command = ServoCommand(name=(servo.name,), position=np.array([target]))
    for _ in range(ticks):
        servo.command(command)
    state = servo.read()
    return f"{state.position[0]:.4f} rad, effort {state.effort[0]:.4f} N.m"


ideal = GenericServoDriver("hinge")
print(ideal.rung, step(ideal))

lossy = GenericServoDriver("hinge", parameters=IntegratedServo.m2.coulomb_viscous(
    output_inertia=0.01, gear_ratio=1.0, coulomb_friction=0.1, viscous_friction=0.03))
print(lossy.rung, step(lossy))
```

```text
M0.ideal 0.5000 rad, effort 0.0000 N.m
M2.coulomb_viscous 0.4990 rad, effort 0.1000 N.m
```

## Any joint model: `model=`

`model=` takes anything the FOC driver's model slot takes (`robot_drivers.foc.model_slot`): a part answering
robot_models' `JOINT_MODEL` (one joint of a MuJoCo world, a rung's `.joint_model()`), a stepped or free-running model,
or a bare float joint. With `model=` the firmware runs its PD loop (`PdLoop`) at the model's own tick (1 ms unless the
model says otherwise), because an arbitrary model does not state its inertia:

```python
from robot_models.joint_model import RigidJointModel

rigid = GenericServoDriver("hinge", model=RigidJointModel())
print(type(rigid.loop).__name__, rigid.period_s, step(rigid, ticks=500))
```

```text
PdLoop 0.001 0.5000 rad, effort 0.0000 N.m
```

## Your own physics

The smallest model the slot takes is a float joint: `position_rad`, `velocity_rad_s` and `step(torque_nm, dt_s)`.
A pendulum on the joint:

```python
import math


class Pendulum:
    """A joint carrying a pendulum: inertia (kg.m^2), viscous damping (N.m.s/rad), gravity (N.m at 90 deg)."""

    def __init__(self, inertia=0.01, damping=0.05, gravity_nm=0.3):
        self.inertia, self.damping, self.gravity_nm = inertia, damping, gravity_nm
        self.position_rad = 0.0
        self.velocity_rad_s = 0.0

    def step(self, torque_nm, dt_s):
        load = self.gravity_nm * math.sin(self.position_rad) + self.damping * self.velocity_rad_s
        self.velocity_rad_s += (torque_nm - load) / self.inertia * dt_s
        self.position_rad += self.velocity_rad_s * dt_s


servo = GenericServoDriver("hinge", model=Pendulum())
print(step(servo, ticks=2000))
print(check(ServoDriver, lambda: GenericServoDriver("hinge", model=Pendulum())))
```

```text
0.4943 rad, effort 0.1423 N.m
ServoDriver: 15 pass, 0 fail
```

The PD loop holds the pendulum 0.33° short of the target, the steady error gravity leaves a proportional loop: real
physics, judged by the same suite. Make the load heavy enough and the textbook loop can no longer hold the servo
command rule's tolerance (25 % of a 5.7° (0.1 rad) step):

```python
report = check(ServoDriver, lambda: GenericServoDriver("hinge", model=Pendulum(gravity_nm=10.0)))
print(report)
print(report.failed[0][0])
```

```text
ServoDriver: 14 pass, 1 fail
command
```

## Why physics comes from robot_models

The twin of every driver runs on robot_models' standard model of its part type, so a vendor twin and the generic
driver are judged on the same physics and differ only in their firmware. The full argument:
[why twins run on robot_models physics](../explanation/twins.md).
