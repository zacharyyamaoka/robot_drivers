# Run a driver's utilities

**Goal:** check a part answers, restart it, find which physical part it is, safely. Utilities are plain methods on
the protocol: `driver.identify()` is `driver.run("identify")`. Each declares a side effect, so a person (or RobotDx)
knows what will happen before it runs:

| side effect | means | example |
|---|---|---|
| `query` | reads only | `check_comms` on every type; a CAN bus's `identify` (reports its address) |
| `changes` | writes settings or state | a switch's `identify` (flashes the light) |
| `interrupts` | drops the stream for a moment | `reboot` on a servo or camera; a camera's `identify` (snapshot) |
| `moves` | moves the part | a servo's `identify` (wiggles ±5°) |

```mermaid
flowchart LR
  driver[A driver] --> list[driver.utilities]
  list --> effect{Side effect}
  effect -->|query| run[driver.run name]
  effect -->|changes, interrupts, moves| person[A person or RobotDx confirms first]
  person --> run
  run --> result([UtilityResult])
```

## See what a driver offers

```python
from robot_drivers import GenericCanBusDriver, GenericRgbdCameraDriver, GenericSwitchDriver

for driver in (GenericRgbdCameraDriver("front"), GenericSwitchDriver("lamps", "light"), GenericCanBusDriver("can0")):
    print(type(driver).__name__)
    for utility in driver.utilities():
        print(f"  {utility.name:12} {utility.side_effect:10} {utility.title}")
```

```text
GenericRgbdCameraDriver
  check_comms  query      Check communication
  reboot       interrupts Reboot…
  identify     interrupts Identify (snapshot)
  startup      query      Start up
GenericSwitchDriver
  check_comms  query      Check communication
  reboot       changes    Reboot…
  identify     changes    Identify (flash)
  startup      query      Start up
GenericCanBusDriver
  check_comms  query      Check communication
  reboot       interrupts Reboot…
  identify     query      Identify (address)
  scan_ids     query      Find devices (scan CAN IDs)
  stop_all     interrupts Stop all
  startup      query      Start up
```

The same names on every type, the title and side effect per type. Each type's table, with the summaries, is on its
[reference page](../reference/types/index.md).

## Run one

A utility returns a `UtilityResult`: `ok`, a `message`, and `values` (plain numbers and strings, so they log and
transport):

```python
camera = GenericRgbdCameraDriver("front")
result = camera.check_comms()
print(result.ok, result.name, sorted(result.values))
result = camera.identify()
print(result.ok, result.message, dict(result.values))
```

```text
True check_comms ['read_ms']
True Identify (snapshot): done {'kind': 'rgbd', 'stamp': 0.06666666666666667, 'width': 64, 'height': 48}
```

A failing utility is a result, not an exception: `ok` is `False` and `message` says why. That is what RobotDx shows
on its button.

## Dry-run anything that is not a query

`run(name, dry_run=True)` says what it would do and does nothing, the step to show a person before a risky click:

```python
lamps = GenericSwitchDriver("lamps", "light")
for utility in lamps.utilities():
    if utility.side_effect != "query":
        plan = lamps.run(utility.name, dry_run=True)
        print(f"{plan.name}: {plan.message}")
result = lamps.identify()
print(result.ok, dict(result.values))
```

```text
reboot: would switch it off and return the settings to the stored ones
identify: would flip it for one second, then put it back as it was
True {'flashed_s': 1.0, 'on': False}
```

## What a part does not offer, and a closed part

An unknown name is a `KeyError` naming what the part does offer. A closed part refuses every utility but `reboot`,
which reopens it:

```python
try:
    lamps.run("calibrate")
except KeyError as error:
    print("KeyError:", error)

bus = GenericCanBusDriver("can0")
bus.close()
print(bus.status(), bus.check_comms().message)
print(bus.reboot().ok, bus.status())
bus.read()
print(bus.status())
```

```text
KeyError: "'lamps' offers no utility 'calibrate'; it offers ['check_comms', 'identify', 'reboot', 'startup']"
offline 'can0' is closed
True initialization
operational
```

## Who calls them

- **You**, in a script or a notebook: the methods above.
- **RobotDx** (io-monitor): reads each type's utilities from `contracts.json` without importing robot_drivers, shows
  one button per utility, and calls `run(name)` (a dry run first for anything that is not a query).
- **like_keras components** (robot_components): expose `run` on the component, so a running robot's utilities are one
  call away.

## Optional utilities: startup, console, and each type's extras

Some utilities are declared for a type but never demanded: a driver offers them when it can, and the conformance suite
judges the ones it offers ([PEP 0009](../peps/0009-driver-descriptions-twins-and-optional-utilities.md)). Every
type shares `startup` (its own utilities in order, idempotent, never moves) and `open_console` (the maker's viewer,
declared as data); a servo adds `clear_faults` and `set_zero`, a CAN bus `scan_ids` and `stop_all`.

```python
import numpy as np
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import ServoCommand

from robot_drivers import Console, GenericCanBusDriver, GenericFOCDriver, auto_startup

servo = GenericFOCDriver("j1", model=RigidJointModel())
servo.command(ServoCommand(name=("j1",), position=np.array([0.0])))
for _ in range(200):
    servo.tick()                                  # no fresh command: the watchdog trips
print(servo.diagnostics().code)
automatic = auto_startup(servo)                   # nobody there: only the query steps run
print(automatic.values["ran"], "| skipped:", automatic.values["skipped"])
print(servo.startup().values["changed"], servo.startup().values["changed"], servo.diagnostics().level)

bus = GenericCanBusDriver("can0", devices={1: servo}, expected_ids=(1, 2),
                          console=Console("tview", ("tview", "-t", "{ids}", "--fdcanusb", "{port}")))
scan = bus.scan_ids()
print(scan.values["ids"], "missing:", scan.values["missing"])
print(bus.run("open_console", dry_run=True).message)
print(bus.stop_all().values["stopped"], servo.firmware.command.mode)
```

```text
WatchdogTimeout
check_comms | skipped: clear_faults
1 0 ok
1 missing: 2
would launch the maker's own viewer on this device (tview, realsense-viewer); it holds the port or stream until it is closed
1 stop
```

`auto_startup(driver, opt_in=True)` runs the `changes` steps too: a deployment opts in, a person's `startup()` always
does. A `moves` step (calibration, homing) is refused outright. `open_console()` launches the tool detached and returns
its pid; it is never run by the suite, only dry-run.
