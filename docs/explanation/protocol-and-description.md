# The protocol and its description

The same contract exists in two forms, for two kinds of reader:

- **The protocol** is code: `ServoDriver`, a `typing.Protocol`. Python reads it. A driver satisfies it, `isinstance`
  checks it, mypy and pyright check calls against it, the conformance suite judges against it.
- **The description** is the protocol serialized as data: robot_models' `Contract` (`ServoDriver.__contract__`), and
  `contracts.json` written from every contract. Programs that must not import a driver read it.

```mermaid
flowchart TB
  protocol["ServoDriver<br/>(typing.Protocol, code)"] -->|"@driver_type<br/>derives"| contract["Contract<br/>ServoDriver.__contract__<br/>(a value)"]
  contract -->|"robot-drivers contracts --write"| json[("contracts.json<br/>shipped in the wheel")]
  json -->|"json.load, no import"| robotdx["RobotDx / io-monitor<br/>a device page + one button<br/>per utility, before any<br/>driver process runs"]
  contract -->|"part_class(contract)"| component["robot_components<br/>one like_keras component class<br/>per contract: ports from<br/>read / command / settings types"]
  protocol -->|"isinstance, check()"| tests["the conformance suite"]
```

## Why two forms

A protocol is the right shape for a programmer: one place, typed, checked by tools. But two of its consumers cannot
or should not import it:

- **RobotDx** (io-monitor) shows a device's page and its standard utilities before any driver process runs, and it
  imports no driver and no robot_drivers. It reads `contracts.json` with `json` from the driver's own environment, so
  it sees exactly the robot_drivers version that driver pins ([PEP 0007](../peps/0007-robotdx-may-call-robot-drivers-launch-on-a.md)).
- **like_keras components** (robot_components) need ports, not methods: `part_class(contract)` builds one component
  class per contract, its input port the command type, its outputs the read type, the settings and the diagnostics.
  It works from the `Contract` value, so any part type gets a component without code of its own.

The description is **derived**, never written by hand: `@driver_type` reads it off the protocol body, and
`robot-drivers contracts --check` (a CI gate) fails when `contracts.json` disagrees with the code. Before
[PEP 0008](../peps/0008-the-protocol-is-the-contract-servodriver-style-protocols.md) the `Contract` was hand-written
beside the protocol, and 9 of 16 protocols said less than their `Contract` did; now there is one source.

## What is in a Contract

=== "Table"

    | field | from | servo |
    |---|---|---|
    | `key` | part type + kind | `servo` |
    | `part_type`, `kind` | `@driver_type("servo", kind=...)` | `servo`, `""` |
    | `protocol` | the decorated class | `ServoDriver` |
    | `read_type` | `read()`'s return | `ServoState` |
    | `command_type` | `command()`'s argument (None for a sensor) | `ServoCommand` |
    | `settings_type` | `settings()`'s return | `ServoConfig` |
    | `utilities` | the `@utility` methods, in order | `check_comms`, `reboot`, `identify` |
    | `page` | `@driver_type(..., page=)` | `SERVO_PAGE`, RobotDx's device page as data |

=== "Source"

    ```python title="src/robot_drivers/driver_type.py" linenums="153"
    --8<-- "src/robot_drivers/driver_type.py:153:163"
    ```

```python
from robot_drivers import ServoDriver, catalog

contract = ServoDriver.__contract__
print(contract.key, contract.read_type.__name__, contract.command_type.__name__, contract.settings_type.__name__)
print(contract.utilities)
entry = catalog.build()["contracts"]["servo"]
print(sorted(entry))
print([utility["name"] for utility in entry["utilities"]])
```

```text
servo ServoState ServoCommand ServoConfig
('check_comms', 'reboot', 'identify')
['key', 'kind', 'optional_utilities', 'page', 'part_type', 'utilities']
['check_comms', 'reboot', 'identify']
```

## Description of a driver, not only of a type

`contracts.json` describes part **types**. What a particular driver is (its maker, the devices it claims, the rung it
has reached) is declared today in its repo's `robot-driver.toml`, read by the [registry](../registry/index.md) and
`robot-drivers match` without importing it ([PEP 0005](../peps/0005-a-driver-registers-its-devices-as-static-driver.md)).

### `describe()`: the description, by its name

The `Contract` above is not a second contract: it is the protocol serialized as plain data, so its name in
robot_drivers is `DriverDescription` and `describe(protocol)` returns it (robot_models' `Contract` record under that
name; `robot_drivers.Contract` still imports, warning). The catalog file is `driver_descriptions.json`;
`contracts.json` stays beside it (a symlink, a copy in the wheel) with the same schema, so RobotDx keeps reading it.

```python
from robot_drivers import DriverDescription, ServoDriver, ServoTwin, catalog, describe

description = describe(ServoDriver)
print(type(description).__name__, isinstance(description, DriverDescription), description is ServoDriver.__contract__)
print(catalog.PATH.name, catalog.LEGACY_PATH.name)
print([utility["name"] for utility in catalog.build()["contracts"]["servo"]["optional_utilities"]])
print(describe(ServoTwin).protocol.__name__, describe(ServoTwin).utilities == description.utilities)
```

```text
Contract True True
driver_descriptions.json contracts.json
['startup', 'open_console', 'clear_faults', 'set_zero']
ServoTwin True
```

The last line is a twin's description: `ServoTwin` is the servo protocol plus `model` (the robot_models joint it runs
on), so it describes the same servo and `check(ServoTwin, make)` also demands the model.
