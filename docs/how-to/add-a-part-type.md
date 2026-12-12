# Add a new part type

**Goal:** a part no protocol covers yet (here a load cell). A part type gets a protocol only if a driver talks to it
([PEP 0009's rule](../explanation/scope.md)): a motor inside a servo, a cable or a marker seen through a camera does
not get one.

A new type is three things, as every type is: the protocol, a stock generic driver, and its place in the tests.

```mermaid
flowchart LR
  protocol[1. Protocol with driver_type] --> generic[2. Stock generic driver]
  generic --> check[check: 11 pass, 1 fail]
  check --> rule[3. Read rule in conformance.py]
  rule --> green[check: 12 pass, 0 fail]
  green --> wire[4. Wire into the package and regenerate contracts]
```

## 1. Declare the protocol

One `typing.Protocol`, decorated with `@driver_type(part_type)` above `@runtime_checkable`. Type every call with
robot_msgs messages (or a frozen settings dataclass, as `EncoderConfig` is), and mark each standard utility with
`@utility`:

```python
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from robot_msgs.sensor import JointState

from robot_drivers import Part, UtilityResult, driver_type, utility


@dataclass(frozen=True, kw_only=True)
class LoadCellSettings:
    """- `tare`: N, subtracted from the force (the reading is force - tare).
    - `filter_bandwidth`: Hz, the low-pass on the force it reports."""

    tare: float | None = None
    filter_bandwidth: float | None = None


@driver_type("load_cell")
@runtime_checkable
class LoadCellDriver(Part, Protocol):
    """Anything that reads one force (`JointState.effort`, N); settings in, no command."""

    def read(self) -> JointState: ...

    def settings(self) -> LoadCellSettings: ...

    def configure(self, changes: LoadCellSettings) -> LoadCellSettings: ...

    @utility(title="Check communication", effect="query", summary="read the force once and report how fast it answered")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts", summary="restart it: live settings return to the stored ones")
    def reboot(self) -> UtilityResult: ...
```

The decorator reads the `Contract` off the body; you never write it:

```python
contract = LoadCellDriver.__contract__
print(contract.key, contract.read_type.__name__, contract.command_type, contract.settings_type.__name__)
print(contract.utilities)
```

```text
load_cell JointState None LoadCellSettings
('check_comms', 'reboot')
```

No `command()` means a sensor (`command_type` is `None`), and the suite then checks that a driver has none. A protocol
that leaves a return untyped is refused when it is defined (`@driver_type` raises `TypeError` naming the call).

## 2. Write its stock generic driver

The generic driver connects to nothing real. Where robot_models has a model of the part, it runs that model (the
servo runs the M0 joint, the encoder the M0 quantiser); a load cell has none yet, so this one reads a constant force:

```python
import numpy as np
from robot_msgs.std import Header

from robot_drivers import PartBase, check, utilities_of


class GenericLoadCellDriver(PartBase):
    """A constant 9.81 N on the cell, read every `period_s`."""

    settings_type = LoadCellSettings
    UTILITIES = utilities_of(LoadCellDriver)

    def __init__(self, name, *, force_n=9.81, period_s=0.001):
        super().__init__(name)
        self.force_n, self.period_s, self.t = force_n, period_s, 0.0
        self.stored = {"tare": 0.0, "filter_bandwidth": 50.0}
        self.live = dict(self.stored)

    def _read(self):
        self.t += self.period_s
        return JointState(name=(self.name,), position=np.zeros(1), effort=np.array([self.force_n - self.live["tare"]]),
                          header=Header(stamp=self.t))

    def _settings(self):
        return LoadCellSettings(**self.live)

    def _apply(self, changes):
        self.live.update(changes)

    def _reset(self):
        self.live = dict(self.stored)


cell = GenericLoadCellDriver("scale")
print(isinstance(cell, LoadCellDriver), cell.read().effort)
report = check(LoadCellDriver, lambda: GenericLoadCellDriver("scale"))
print(report)
for name, why in report.failed:
    print(f" - {name}: {why}")
```

```text
True [9.81]
LoadCellDriver: 11 pass, 1 fail
 - read: KeyError: 'load_cell'
```

## 3. Give the suite its read rule

That one red check is the suite asking for the rule only this type gets: what a good `read()` looks like. Each type
has one in `src/robot_drivers/conformance.py`'s `_READ_RULES` (an actuator also has a command rule in
`_COMMAND_RULES`). This block adds it at runtime to show the effect; in the repo you add the function and the dict
entry:

```python
from robot_drivers import conformance


def _load_cell_read(part, state):
    """One force, named for the part, finite."""
    assert tuple(state.name) == (part.name,), f"JointState names {state.name}, the part is {part.name!r}"
    assert np.isfinite(np.asarray(state.effort, dtype=float)).all(), f"force {state.effort} must be finite"


conformance._READ_RULES["load_cell"] = _load_cell_read
print(check(LoadCellDriver, lambda: GenericLoadCellDriver("scale")))
del conformance._READ_RULES["load_cell"]  # this page's demo only
```

```text
LoadCellDriver: 12 pass, 0 fail
```

## 4. Wire it into the package

For the real thing, in a robot_drivers branch:

1. `src/robot_drivers/load_cell.py`: the settings, the protocol, `UTILITIES = utilities_of(LoadCellDriver)` and
   `LOAD_CELL = LoadCellDriver.__contract__` (copy `encoder.py`'s shape; a `page=` from `pages.py` gives RobotDx its
   device page).
2. `src/robot_drivers/__init__.py`: import it and add `LOAD_CELL` to `CONTRACTS`; `by_type.py` maps the robotparts
   part type to it.
3. `src/robot_drivers/ideal.py`: `GenericLoadCellDriver`, exported as `Generic` + the protocol's name.
4. `src/robot_drivers/conformance.py`: the read rule (and a command rule for an actuator).
5. Regenerate what is derived from the code, and run the tests:

```bash
uv run --project /home/bam/robot_drivers robot-drivers contracts --write
```

```bash
uv run --project /home/bam/robot_drivers --group dev python /home/bam/robot_drivers/tools/make_driver_type_docs.py
```

```bash
uv run --project /home/bam/robot_drivers --group dev pytest -q /home/bam/robot_drivers/tests
```

The first writes `contracts.json` (the contracts as data, which RobotDx reads without importing robot_drivers); the
second writes the new type's [reference page](../reference/types/index.md) and the tests check that `mkdocs.yml`
lists it. Record the decision as a PEP (`docs/peps/`), with the alternative that lost.
