# Check a driver

The README's quick start runs the servo suite on the stock generic servo. Moved here from the README (Zach,
2026-12-11: "really slim it down... most of the stuff should be in the documentation"); `tests/test_readme.py` runs
the marked block and checks its output, exactly as it does the README's.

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
ServoDriver: 14 pass, 1 fail
 - command
```
<!-- --8<-- [end:failing-driver] -->

A driver package adopts the whole ladder in one test file (the shape, not run here: it imports a driver package):

```python
from robot_drivers import ServoDriver
from robot_drivers.testing import DriverTests
from driver_moteus import MoteusServoDriver, MoteusServoTwin

class TestMoteus(DriverTests):
    protocol = ServoDriver
    twin = lambda: MoteusServoTwin("hinge")
    replay_bundle = "docs/evidence"
```

More: [adopt the ladder in a driver](../how-to/adopt-the-ladder.md).
