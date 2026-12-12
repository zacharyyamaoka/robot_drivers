# The three pieces

robot_drivers is three things per part type, and nothing else:

1. **The protocol**: the outside of a part type, a `typing.Protocol` such as `ServoDriver`, declared with
   `@driver_type(...)`. Its methods take and return robot_msgs types. It is the whole contract.
2. **The stock generic driver**: one `Generic…Driver` per protocol (`GenericServoDriver`, `GenericRgbdCameraDriver`, …)
   that connects to nothing real, runs a robot_models physics model, and passes every test.
3. **The shared tests**: the same suite judges every driver of a type through the same outer contract:
   `check(protocol, make) -> Report`, `robot_drivers.testing.DriverTests`, and the D0–D3 ladder.

```mermaid
flowchart TB
  subgraph rd["robot_drivers"]
    protocol["<b>1 · protocol</b><br/>ServoDriver (typing.Protocol)<br/>@driver_type('servo')<br/>read · command · settings · configure<br/>@utility check_comms · reboot · identify"]
    generic["<b>2 · stock driver</b><br/>GenericServoDriver<br/>= GenericFOCDriver over the M0 joint<br/>model= swaps the physics"]
    tests["<b>3 · tests</b><br/>check(protocol, make) → Report<br/>DriverTests · the D0–D3 ladder"]
  end
  msgs[("robot_msgs<br/>ServoCommand · ServoState · ServoConfig")]
  models[("robot_models<br/>Part · PartBase · the physics models")]
  vendor["vendor driver<br/>driver_moteus · driver_realsense · …<br/>(real backend + firmware twin)"]
  msgs -->|"typed with"| protocol
  models -->|"Part calls, Contract"| protocol
  models -->|"physics"| generic
  generic -. "is a" .-> protocol
  vendor -. "is a" .-> protocol
  tests -->|"judges"| generic
  tests -->|"judges, the same way"| vendor
  protocol -->|"says which suite"| tests
```

## How they relate

**The protocol is the contract.** A driver is a `ServoDriver` because it has the calls (`isinstance(driver,
ServoDriver)`); no base class is required. `@driver_type` reads everything else off the protocol's body: `read()`'s
return is the read type, `command()`'s argument the command type, `settings()`'s return the settings type, and each
`@utility` method a standard utility with its title and side effect. It stores the result, robot_models' `Contract`,
as `ServoDriver.__contract__`. Nothing else declares the contract, so the two cannot disagree
([PEP 0008](../peps/0008-the-protocol-is-the-contract-servodriver-style-protocols.md)).

=== "Diagram"

    ```mermaid
    flowchart LR
      body["protocol body<br/>read() -> ServoState<br/>command(ServoCommand)<br/>settings() -> ServoConfig<br/>@utility identify()"] -->|"@driver_type('servo')"| contract["Contract<br/>key 'servo'<br/>read_type · command_type<br/>settings_type · utilities · page"]
      contract --> suite["the conformance suite<br/>(check)"]
      contract --> comp["one like_keras component class<br/>(robot_components)"]
      contract --> json["contracts.json<br/>(RobotDx)"]
    ```

=== "Source"

    ```python title="src/robot_drivers/driver_type.py" linenums="153"
    --8<-- "src/robot_drivers/driver_type.py:153:163"
    ```

**Utilities are plain methods on the protocol.** `driver.identify()` is `driver.run("identify")`. robot_models'
`PartBase` gives every driver built on it `check_comms()`, `reboot()` and `identify()`, each dispatching through
`run()`, so a driver repo writes only `_identify()` (what to wiggle) and inherits the rest. RobotDx and the like_keras
components call `run(name)`: one path for every caller.

**The stock driver proves the protocol can be met.** `GenericServoDriver` is the generic FOC firmware
(`GenericFOCDriver`) with robot_models' ideal joint in its model slot. It is the reference every conformance row is
read against, a stand-in part for a component or skill test, and the twin a new driver starts from. See
[twins and physics](twins.md).

**The tests are the same for everyone.** `check(ServoDriver, make)` runs the servo suite on whatever `make` builds:
the stock driver, a vendor's firmware twin, your [toy driver](../tutorial/your-own-driver.md). `DriverTests` puts the
same suite, plus the rest of the [ladder](ladder.md), into a driver repo's pytest run. A suite that a broken driver
passes would be worthless, so the gallery shows [broken drivers going red](../gallery/plot_03_broken_drivers.md).

## What it is not

- **Not the physics.** Models and the inner contracts a twin pushes on them through (`JOINT_MODEL`, `CAMERA_MODEL`)
  are [robot_models](https://github.com/zacharyyamaoka/robot_models)'.
- **Not a vendor driver.** Each maker's real backend and firmware twin live in its own `driver_<maker>` repo.
- **Not the component.** Wrapping a driver on like_keras ports is robot_components' job (the D-ladder ends at the
  protocol; the component ladder C0–C2 is theirs).
- **Not a process manager.** Starting and stopping a deployed device is like_keras' CLI (`lk start | stop | status`).

[Scope](scope.md) has the full list.
