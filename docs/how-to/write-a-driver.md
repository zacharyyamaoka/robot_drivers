# Write a driver for a new device

**Goal:** a new device (a relay board, a servo, a camera) speaks a part type robot_drivers already has a protocol
for. You write the driver in its own `driver_<maker>` repo; robot_drivers gives you the protocol to meet and the tests
that judge it.

```mermaid
flowchart LR
  sdk["vendor SDK<br/>(its words, its units)"] --> driver["your driver<br/>_read · _command · _settings<br/>_apply · _reset · _identify"]
  driver -->|"is a"| protocol["SwitchDriver<br/>(the protocol)"]
  twin["twin: the same driver<br/>over a fake / simulated SDK"] --> check{"check(SwitchDriver, twin)"}
  check -- red --> driver
  check -- green --> tests["DriverTests in CI<br/>+ robot-driver.toml"]
```

## 1. Read the protocol you are meeting

Each part type's reference page starts with the protocol's own source: [servo](../reference/types/servo.md),
[RGB-D camera](../reference/types/camera-rgbd.md), [switch](../reference/types/switch-light.md), … Note the three
messages (what `read()` returns, what `command()` takes, the settings type), the utilities, and the type's own read
and command rules in the Conformance section. Everything is robot_msgs types: your driver converts the vendor's words
to them, never the other way round.

## 2. Wrap the vendor SDK in six methods

Here the "vendor SDK" is a stand-in class with its own words (channels, levels, milliseconds, an error string), the
way a real one has. Subclass robot_models' `ActuatorBase` (an actuator) or `PartBase` (a sensor); it answers
`status()`, `diagnostics()`, `utilities()`, `run()` and `close()` and checks every `configure()` for you.

```python
class AcmeRelaySdk:
    """Stands in for a vendor's Python SDK: channel numbers, raw ints, its own errors."""

    def __init__(self, port):
        self.port, self.channels, self.timeout_ms = port, {1: 0, 2: 0}, 0

    def set_channel(self, channel, level):
        self.channels[channel] = level

    def get_channel(self, channel):
        return self.channels[channel]

    def set_watchdog_ms(self, ms):
        if ms and not 1000 <= ms <= 600_000:
            raise RuntimeError(f"E_RANGE watchdog {ms}")
        self.timeout_ms = ms


from robot_msgs.control import SwitchCommand, SwitchState

from robot_drivers import ActuatorBase, SwitchDriver, SwitchConfig
from robot_drivers.switch import UTILITIES


class AcmeRelayLight(ActuatorBase):
    """One channel of an Acme relay board, switching a light."""

    settings_type = SwitchConfig
    command_type = SwitchCommand
    UTILITIES = UTILITIES  # the switch's standard utilities: check_comms, reboot, identify
    kind = "light"

    def __init__(self, name, sdk, channel, *, simulated):
        super().__init__(name)
        self.sdk, self.channel, self.simulated = sdk, channel, simulated
        self.stored = SwitchConfig(watchdog_timeout=0.0)

    def _read(self):
        return SwitchState(name=(self.name,), on=bool(self.sdk.get_channel(self.channel)))

    def _command(self, command):
        self.sdk.set_channel(self.channel, int(command.on))

    def _settings(self):
        return SwitchConfig(watchdog_timeout=self.sdk.timeout_ms / 1000)  # ms -> s: SI at the boundary

    def _apply(self, changes):
        try:
            self.sdk.set_watchdog_ms(round(changes["watchdog_timeout"] * 1000))
        except RuntimeError as error:  # the vendor's error, in the protocol's words
            raise ValueError(f"{self.name!r}: {error}") from error

    def _reset(self):
        self.sdk.set_channel(self.channel, 0)
        self._apply({"watchdog_timeout": self.stored.watchdog_timeout})

    def _identify(self):
        was = self.sdk.get_channel(self.channel)
        self.sdk.set_channel(self.channel, 1 - was)
        self.sdk.set_channel(self.channel, was)
        return {"flashed": 1}


lamps = AcmeRelayLight("lamps", AcmeRelaySdk("sim"), channel=1, simulated=True)
lamps.command(SwitchCommand(name=("lamps",), on=True))
print(lamps.read())
print(isinstance(lamps, SwitchDriver))
```

```text
SwitchState(name=('lamps',), on=True)
True
```

Rules the base and the suite hold you to:

- **SI and robot_msgs at the boundary.** The SDK's milliseconds become seconds in `_settings` / `_apply`.
- **Refuse, never clamp.** A value the device rejects is a `ValueError` and nothing changes; the suite checks both.
- **`simulated`.** `True` for a twin, `False` for the real backend: the suite refuses to move, interrupt or change a
  part that is not simulated, so it can never be pointed at a real device by accident.

## 3. Judge it on a twin

The twin is your driver over something that is not the device: here a fresh in-memory SDK; for a real driver, the
vendor's firmware copied onto robot_models' standard model of the type (see
[why twins run on robot_models physics](../explanation/twins.md)). `change` / `refused` tell the suite which settings
`configure` must accept and refuse when it cannot derive them (this switch's only setting is 0 by default):

```python
from robot_drivers import check


def twin():
    return AcmeRelayLight("lamps", AcmeRelaySdk("sim"), channel=1, simulated=True)


report = check(SwitchDriver, twin, change=SwitchConfig(watchdog_timeout=10.0),
               refused=SwitchConfig(watchdog_timeout=0.5))
print(report)
for outcome in report.outcomes:
    if outcome.result != "pass":
        print(f"{outcome.check:14} {outcome.result}: {outcome.detail}")
```

```text
SwitchDriver: 15 pass, 0 fail
camera_info    n/a: only a camera has camera_info()
twin_model     n/a: no Twin protocol for a switch yet (robot_drivers.twin.TWINS)
encoder_zero   n/a: only an encoder has a zero offset
```

## 4. Make it permanent

1. Put the same suite in the driver repo's tests, with the rest of the ladder:
   [run DriverTests in your driver's CI](driver-tests-ci.md).
2. Declare the driver and the devices it claims in `robot-driver.toml`, and pass `robot-drivers check`:
   [add a new device](add-a-device.md).
3. Wrap it for a robot: [wrap a driver as a component](component.md).

## 5. Describe it, and offer what else it can do

`describe(SwitchDriver)` is the type's description as data (what `driver_descriptions.json` ships for RobotDx); your
driver states what it is in `robot-driver.toml`. To offer `startup` (and `open_console` when the maker has a viewer),
put `StandardUtilities` first in its bases: `STARTUP_STEPS` lists its own utilities in order, `console` is a
`Console(tool, argv)`.

```python
from robot_drivers import StandardUtilities, SwitchDriver, check, describe

print(describe(SwitchDriver).key, describe(SwitchDriver).utilities)


class StartingRelayLight(StandardUtilities, AcmeRelayLight):
    STARTUP_STEPS = ("check_comms",)


def starting_twin():
    return StartingRelayLight("lamps", AcmeRelaySdk("sim"), channel=1, simulated=True)


lamp = starting_twin()
print(dict(lamp.startup().values), [u.name for u in lamp.utilities()])
print(check(SwitchDriver, starting_twin, change=SwitchConfig(watchdog_timeout=10.0),
            refused=SwitchConfig(watchdog_timeout=0.5)))
```

```text
switch/light ('check_comms', 'reboot', 'identify')
{'steps': 'check_comms', 'ran': 'check_comms', 'skipped': '', 'changed': 0} ['check_comms', 'reboot', 'identify', 'startup']
SwitchDriver: 15 pass, 0 fail
```
