# Twins and physics

Every driver has a **twin**: the same driver code with the device replaced by something that runs on a computer.
robot_drivers holds every twin to one rule: **the twin runs on robot_models' standard model of its part type**,
through robot_models' inner contract (`JOINT_MODEL` for a servo, `CAMERA_MODEL` for a camera). A servo twin may copy
moteus's firmware byte for byte, but the joint it pushes on is robot_models'.

```mermaid
flowchart LR
  cmd["ServoCommand"] --> fw
  subgraph twin["a servo twin"]
    fw["firmware<br/>(the vendor's loop copied,<br/>or the textbook one)"] -->|"effort, through<br/>JOINT_MODEL"| slot["model slot"]
    slot --> model[("robot_models physics<br/>M0 ideal · a rung · MuJoCo")]
    model -->|"joint state"| fw
  end
  fw --> state["ServoState"]
```

## Why the physics comes from robot_models

**One physics, many firmwares.** What differs between two servo drivers is the firmware: moteus's position loop,
an ODrive's, the textbook PD in `GenericFOCDriver`. The joint they drive is the same kind of thing. If each driver
brought its own physics, a twin that behaved differently from another would not say whether the firmware or the
physics differed. With one standard model under every twin, a difference is the firmware's
([PEP 0004](../peps/0004-every-foc-driver-is-one-type-the-servo.md): every FOC driver is one type with one model slot).

**The physics already exists, with a ladder.** robot_models has each part type's models from M0 (ideal) up through
friction, thermal and learned rungs, each with its parameters and references. A twin that plugs into it gets the
whole ladder: the same driver runs on M0 in a unit test and on a measured M2 rung or one joint of a MuJoCo world in a
sim-to-real check, by changing only what is in the slot.

**It is checked, not hoped.** `DriverTests` fails, not skips, a twin that does not declare its standard model
(`inner`), and `ladder.model_is_standard` refuses physics from outside robot_models:

=== "Rule"

    A twin's `inner` must build a robot_models part over a robot_models model. The ruler is
    `test_the_twin_runs_on_the_standard_model` in `DriverRulers`; this function is its test.

=== "Source"

    ```python title="src/robot_drivers/ladder.py" linenums="222"
    --8<-- "src/robot_drivers/ladder.py:222:231"
    ```

## The stock driver is the reference twin

`GenericServoDriver` is the generic FOC firmware over the M0 joint: no vendor, no device. It is what a vendor twin is
compared against, and the starting point for a new one. `model=` and `parameters=` swap the physics without touching
the firmware ([use a custom physics model](../how-to/custom-physics.md)); the gallery shows
[one protocol on three physics](../gallery/plot_02_servo_step_response.md).

```python
from robot_drivers import GenericServoDriver
from robot_drivers.ladder import model_is_standard

servo = GenericServoDriver("hinge")
print(type(servo).__mro__[1].__name__, servo.rung, type(servo.loop).__name__)
print(type(servo.model).__name__, "over", type(servo.model.model).__name__, "->", model_is_standard(servo.model))


class HomeMadeJoint:  # physics from outside robot_models
    position_rad, velocity_rad_s = 0.0, 0.0

    def step(self, torque_nm, dt_s):
        pass


home_made = GenericServoDriver("hinge", model=HomeMadeJoint())
print(model_is_standard(home_made.inner.model))
```

```text
GenericFOCDriver M0.ideal IdealLoop
JointModelBehindContract over ServoJointModel -> None
the model behind it is docs_explanation_twins.HomeMadeJoint, not a robot_models model
```

(`None` means no objection. The module name in the last line is where this page's code ran.) A home-made model still
drives the servo, and is fine for a quick study ([custom physics](../how-to/custom-physics.md)); it just cannot be
a driver's declared twin physics.

## What a twin is judged on (D2)

A twin is not judged on physics accuracy (that is sim2real's job, against the real arm). It is judged on behaving
like the device's firmware: a **recorded real session** replayed on the twin must give the same accept, reject and
clamp at every step. That is the D2 rung of the [ladder](ladder.md). The conformance suite runs on the twin too,
because the suite may move and change a part and the twin is the part it is safe to do that to.
