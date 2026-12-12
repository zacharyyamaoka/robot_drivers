# 1 · Drive the generic servo

You will make the stock servo driver, read it, command it, change a setting, run its utilities, and then judge it
with the same suite every servo driver in every `driver_*` repo is judged by. Nothing here needs hardware:
`GenericServoDriver` connects to nothing real. Underneath it is robot_models' ideal joint (model rung M0: an inertia,
nothing resisting), moved one period per `command()`.

Every block on this page runs, in order, in one Python session, and prints exactly what is shown under it
(`tests/test_docs_code_runs.py` holds it to that).

```bash
uv run --project /home/bam/robot_drivers python
```

```mermaid
flowchart LR
  servo[GenericServoDriver hinge] --> read[read: ServoState]
  servo --> command[command: ServoCommand]
  servo --> settings[settings and configure]
  servo --> utilities[utilities and run]
  servo --> check[check ServoDriver: the suite every servo driver faces]
```

## Make a driver and read it

```python
from robot_drivers import GenericServoDriver, ServoDriver

servo = GenericServoDriver("hinge")
print(isinstance(servo, ServoDriver))
print(servo.status())
state = servo.read()
print(type(state).__name__, state.name, state.position, servo.status())
```

```text
True
initialization
ServoState ('hinge',) [0.] operational
```

- `isinstance(servo, ServoDriver)` is the first test any driver passes: `ServoDriver` is a `typing.Protocol`, so
  having every call is what makes a servo driver. No base class is required.
- `read()` returns robot_msgs' `ServoState`, named exactly `("hinge",)`: a servo is one joint.
- The part is `initialization` until something has answered, then `operational`.

## Command it

A command is robot_msgs' `ServoCommand`, naming the joint. The generic servo advances one `period_s` (10 ms) per
`command()`, never on `read()`, and moves at most `max_velocity` (2 rad/s) toward the target:

```python
import numpy as np
from robot_msgs.control import ServoCommand

target = ServoCommand(name=("hinge",), position=np.array([0.5]))
for tick in range(30):
    servo.command(target)
    if tick % 5 == 4:
        print(f"t={(tick + 1) * servo.period_s:.2f} s  position={servo.read().position[0]:.3f} rad")
```

```text
t=0.05 s  position=0.100 rad
t=0.10 s  position=0.200 rad
t=0.15 s  position=0.300 rad
t=0.20 s  position=0.400 rad
t=0.25 s  position=0.500 rad
t=0.30 s  position=0.500 rad
```

A command naming another joint is refused before anything is sent:

```python
try:
    servo.command(ServoCommand(name=("elbow",), position=np.array([0.0])))
except ValueError as error:
    print("refused:", error)
```

```text
refused: 'hinge' takes a command naming ('hinge',), got ('elbow',)
```

## Change a setting

Settings are robot_msgs' `ServoConfig` (imported here by its robot_drivers name, `ServoConfig`). `configure()` takes
only the fields you name, applies them and returns the settings as the device reads them back. A value over a limit
is refused, never clamped:

```python
from robot_drivers import ServoConfig

print(servo.settings())
print(servo.configure(ServoConfig(max_velocity=1.0)))
try:
    servo.configure(ServoConfig(max_effort=50.0))
except ValueError as error:
    print("refused:", error)
```

```text
ServoConfig(max_effort=4.0, max_velocity=2.0)
ServoConfig(max_effort=4.0, max_velocity=1.0)
refused: hinge: max_effort=50.0 is above its limit 10.0
```

## Run its utilities

The utilities are methods on the protocol, each with a title and a side effect a person is warned about. A dry run
says what it would do and does nothing:

```python
for utility in servo.utilities():
    print(f"{utility.name:12} {utility.side_effect:10} {utility.title}")

plan = servo.run("identify", dry_run=True)
print(plan.dry_run, plan.message)
result = servo.identify()
print(result.ok, result.message, f"{servo.read().position[0]:.3f} rad")
```

```text
check_comms  query      Check communication
reboot       interrupts Reboot…
identify     moves      Identify (wiggle)
clear_faults changes    Clear faults
set_zero     changes    Set zero here…
startup      changes    Start up
True would a slow +-5 deg wiggle about where it is, three cycles at ~1 Hz, then hold where it started
True Identify (wiggle): done 0.500 rad
```

`servo.identify()` is `servo.run("identify")`: RobotDx and the like_keras components call `run()`, you can call
either. The wiggle ends where it started (28.6°, 0.5 rad), which the conformance suite checks to within 1°.

## Health and closing

```python
print(servo.diagnostics().level, servo.diagnostics().mode)
servo.close()
print(servo.status())
```

```text
ok operational
offline
```

## Judge it

`check(protocol, make)` runs the protocol's conformance suite. `make` builds a fresh driver for each check, so one
check's state never leaks into the next:

```python
from robot_drivers import check

report = check(ServoDriver, lambda: GenericServoDriver("hinge"))
print(report)
for outcome in report.outcomes:
    print(f"{outcome.check:18} {outcome.result}")
```

```text
ServoDriver: 16 pass, 0 fail
surface            pass
no_threads         pass
utilities          pass
lifecycle          pass
diagnostics        pass
read               pass
camera_info        n/a
command            pass
twin_model         pass
settings           pass
configure          pass
configure_refuses  pass
check_comms        pass
unknown_utility    pass
dry_run            pass
reset              pass
identify           pass
encoder_zero       n/a
```

`n/a` is never a pass: `camera_info` is for cameras, `encoder_zero` for encoders. `twin_model` looks inside the twin:
the 5.7° step moved the robot_models joint in `model`, and `read()` reads that joint. What each check asserts is on the
[servo reference page](../reference/types/servo.md#conformance).

**Next:** [2 · Check a driver](check-a-driver.md), a driver that ignores its commands goes red.
