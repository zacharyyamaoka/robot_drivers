# 3 · Write your own driver

Now a servo driver of your own, from nothing: no generic driver underneath, no device. It jumps straight to wherever
it is told. You write only what is yours; robot_models' `ActuatorBase` does the bookkeeping every driver repeats
(`status()`, `diagnostics()`, checking a `configure`, dispatching `run()` with its dry run, refusing a command that
names another joint).

What a driver on `ActuatorBase` writes:

| method | returns / does |
|---|---|
| `_read()` | the type's read message (`ServoState`) |
| `_command(command)` | act on a command the base already checked |
| `_settings()` | the settings as the device reports them now |
| `_apply(changes)` | set the named fields (raise `ValueError` to refuse) |
| `_reset()` | come back at the stored settings (what `reboot()` runs) |
| `_identify()` | show which physical part this is, harmlessly |

```mermaid
flowchart LR
  toy[ToyServo on ActuatorBase: you write _read, _command, _settings, _apply, _reset, _identify] --> red[check: first try red]
  red --> fix[fix what the failure names]
  fix --> green[check: green]
```

## First try: red

```python
import numpy as np
from robot_msgs.control import ServoCommand, ServoState

from robot_drivers import ActuatorBase, ServoDriver, ServoConfig, check
from robot_drivers.servo import UTILITIES


class ToyServo(ActuatorBase):
    """A servo that jumps straight to where it is told: no physics, no device."""

    settings_type = ServoConfig
    command_type = ServoCommand
    UTILITIES = UTILITIES  # the servo's standard utilities: check_comms, reboot, identify

    def __init__(self, name):
        super().__init__(name)
        self.position = 0.0
        self.max_effort = 4.0

    def _read(self):
        return ServoState(name=(self.name,), position=np.array([self.position]),
                          velocity=np.zeros(1), effort=np.zeros(1))

    def _command(self, command):
        if not np.isnan(command.position[0]):
            self.position = float(command.position[0])

    def _settings(self):
        return ServoConfig(max_effort=self.max_effort)

    def _apply(self, changes):
        self.max_effort = float(changes["max_effort"])

    def _reset(self):
        self.position = 0.0


report = check(ServoDriver, lambda: ToyServo("hinge"))
print(report)
for name, why in report.failed:
    print(f" - {name}: {why}")
```

```text
ServoDriver: 13 pass, 2 fail
 - reset: after reboot these settings did not return to the part's initial ones: ['max_effort']
 - identify: identify: UtilityResult(name='identify', ok=False, message="AttributeError: 'ToyServo' object has no attribute '_identify'", dry_run=False, values=mappingproxy({}))
```

Two real bugs, each named by the check that caught it:

- **reset**: the check configures a change, runs `reboot`, and expects the initial settings back. `_reset` put the
  joint back but forgot `max_effort`. (The check is still called `reset`, its name before the utility became
  `reboot`, because driver repos pin it in their tests.)
- **identify**: the servo protocol declares `identify()`, so RobotDx will offer it; `ToyServo` has nothing to run.

## Fix it: green

```python
class ToyServo(ToyServo):
    STORED_MAX_EFFORT = 4.0

    def _reset(self):
        self.position = 0.0
        self.max_effort = self.STORED_MAX_EFFORT  # reboot restores the stored settings

    def _identify(self):
        start = self.position
        for offset in (0.087, -0.087, 0.0):  # a +-5 deg wiggle, back where it started
            self.position = start + offset
        return {"wiggled_rad": 0.087}


report = check(ServoDriver, lambda: ToyServo("hinge"))
print(report)
```

```text
ServoDriver: 15 pass, 0 fail
```

`ToyServo` now passes the same 15 checks as the stock driver and as every vendor driver. It is a `ServoDriver`
because it has the calls, and a good one because the suite says so.

## What a real driver adds

A real driver writes the same six methods against its vendor's SDK instead of a float, and then climbs the rest of
the ladder (D0 the vendor SDK alone, D1 the message round trip, D2 a firmware twin that replays a recorded session,
D3 this protocol). The how-to [write a driver for a new device](../how-to/write-a-driver.md) walks it through; the
[ladder](../explanation/ladder.md) explains why each rung exists.
