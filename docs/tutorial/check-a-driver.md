# 2 · Check a driver

The [first step](first-servo.md) judged the stock servo and everything passed. A suite that only ever says pass
proves nothing, so here it says fail: a driver that ignores its commands. `tests/test_readme.py` runs the marked
block and checks its output, as it does the README's quick start.

<!-- --8<-- [start:failing-driver] -->
A driver that ignores its commands fails the same suite:

```python
from robot_drivers import ServoDriver, GenericServoDriver, check

class LazyServo(GenericServoDriver):
    def command(self, command):
        pass  # ignores every command

report = check(ServoDriver, lambda: LazyServo("hinge"))
print(report)
for name, why in report.failed:
    print(" -", name)
```

```text
ServoDriver: 14 pass, 2 fail
 - command
 - twin_model
```
<!-- --8<-- [end:failing-driver] -->

```mermaid
flowchart LR
  lazy[LazyServo: ignores every command] --> check[check ServoDriver]
  check --> report([ServoDriver: 14 pass, 2 fail])
  report --> why([command: after 300 ticks the servo is 5.730 deg from a 5.73 deg step])
  report --> inside([twin_model: the model inside the twin moved 0.000 deg])
```

## Read why it failed

Each failure carries the reason, in the words of the check that failed:

```python
for name, why in report.failed:
    print(f"{name}: {why}")
```

```text
command: after 300 ticks the servo is 5.730 deg from a 5.73 deg step
twin_model: commanded a 5.73 deg step through the outside: the model inside the twin moved 0.000 deg (read() moved 0.000 deg): the twin does not move its own model
```

The servo command rule steps the target 0.1 rad (5.7°) and allows 25 % of it as error after 300 ticks (3 s at 10 ms).
`LazyServo` never moved, so it is the whole step away. `twin_model` looks inside: the same step, and the robot_models
model in the twin (`model`) must be what moved, with `read()` reading it ([twins](../explanation/twins.md)). The rule's code is on the
[servo reference page](../reference/types/servo.md#conformance), under *Command rule*.

## The verdict is a value

`check` returns a `Report`. It is falsy when anything failed, so a test can assert it directly:

```python
print(bool(report), report.ok, len(report.passed), [name for name, _ in report.na])
```

```text
False False 14 ['camera_info', 'encoder_zero']
```

## In a driver package

A driver package adopts the whole ladder in one test file. This is the shape (not run here: it imports
`driver_moteus`, a driver package):

<!-- not run: imports driver_moteus, a separate package -->
```python
from robot_drivers import ServoDriver
from robot_drivers.testing import DriverTests
from driver_moteus import MoteusServoDriver, MoteusServoTwin

class TestMoteus(DriverTests):
    protocol = ServoDriver
    twin = lambda: MoteusServoTwin("hinge")
    replay_bundle = "docs/evidence"
```

How to run it in CI: [run DriverTests in your driver's CI](../how-to/driver-tests-ci.md).

**Next:** [3 · Write your own driver](your-own-driver.md), from nothing, red first, then green.
