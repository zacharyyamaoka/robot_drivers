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
GenericSwitchDriver
  check_comms  query      Check communication
  reboot       changes    Reboot…
  identify     changes    Identify (flash)
GenericCanBusDriver
  check_comms  query      Check communication
  reboot       interrupts Reboot…
  identify     query      Identify (address)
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
KeyError: "'lamps' offers no utility 'calibrate'; it offers ['check_comms', 'identify', 'reboot']"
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

!!! info "TODO: more utilities land with the API lane"

    In flight on 2026-12-11, not on main yet: `startup` (an ordered bring-up of the driver's own utilities, safe to
    auto-run when every step is a query), `open_console` (launch the maker's own viewer: tview, realsense-viewer),
    `scan_ids` and `stop_all` on a CAN bus, `clear_faults` and `set_zero` on a servo. The proposal and the vendor
    evidence behind each name: [driver utilities research](../research/driver-utilities-2026-12-11.md). This page gains
    their examples when they land.
