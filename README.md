# robot-drivers

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**a driver (any part type) in → the same outside contract and the same D0–D3 acceptance ladder out (ending at the protocol)**

**Every robot part type gets three things: a protocol, a generic driver, and the tests.**

1. **Protocol** — the outside of a part type: what you send it, what it reports, its settings and utilities. `ServoDriver`, `GripperDriver`, `RgbdCameraDriver`, `ConveyorDriver`, … One protocol per type; it is the whole contract.
2. **Generic driver** — the stock implementation of each protocol. It talks to no hardware (it runs a robot_models physics model) and passes every test. `GenericServoDriver`, `GenericGripperDriver`, …
3. **Tests** — one suite per protocol. Any driver that claims a protocol is judged by the same suite, then climbs the same D0–D3 ladder (vendor SDK → our driver → firmware twin → the protocol); the like_keras component and RobotDx are robot_components' component ladder (C0–C2).

📖 **[Docs](https://zacharyyamaoka.github.io/robot_drivers/)** · [Gallery](https://zacharyyamaoka.github.io/robot_drivers/gallery/) · [Contract](https://zacharyyamaoka.github.io/robot_drivers/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/robot_drivers/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
uv pip install -e /home/bam/robot_drivers   # private: no public remote yet (docs/peps/0001)
```
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
from robot_drivers import ServoDriver, GenericServoDriver, check

servo = GenericServoDriver("hinge")
print(isinstance(servo, ServoDriver))
print(servo.read().position)

report = check(ServoDriver, lambda: GenericServoDriver("hinge"))
print(report)
```

```text
True
[0.]
ServoDriver: 15 pass, 0 fail
```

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

A driver package adopts the whole ladder in one test file:

```python
from robot_drivers import ServoDriver
from robot_drivers.testing import DriverTests
from driver_moteus import MoteusServoDriver, MoteusServoTwin

class TestMoteus(DriverTests):
    protocol = ServoDriver
    twin = lambda: MoteusServoTwin("hinge")
    replay_bundle = "docs/evidence"
```
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- The protocol of every part type, which is its whole contract (`@driver_type` derives the `Contract` from it;
  docs/peps/0008): `ServoDriver`, `RgbCameraDriver` / `RgbdCameraDriver` / `HyperspectralCameraDriver`,
  `GripperDriver`, `ConveyorDriver`, `EncoderDriver`, `ComputeDriver` and the computer's parts (`CpuDriver`, …),
  `CanBusDriver`, `SwitchDriver`. Each utility is a method on the protocol (`driver.reboot()`, `driver.identify()`).
- The stock generic driver per type (`GenericServoDriver`, `GenericRgbdCameraDriver`, `GenericGripperDriver`, …) over
  the M0 models by default, `GenericFOCDriver` (the `FocDriver` type's textbook firmware, docs/peps/0004) and
  `GenericCamera` beneath them, the `HardwareInterface*` adapters.
- The tests every driver gets: `check(protocol, make)` (one suite per type), `robot_drivers.testing.DriverTests`, the
  D0–D3 `ladder` (D3: `check_protocol`, the driver against its part type's `robot_components.driver_protocols`
  Protocol, loaded without like_keras). `component` is a deprecated shim over `robot_components.component`.
- The old names (`SERVO`, `Servo`, `IdealServo`, `Case`, `DriverSpec` + `DriverRulers`, …) keep importing; the
  renamed ones warn with their new name.

**Out of scope, and where to look instead:**

- The physics models and the INNER contracts a twin pushes on them through (`JOINT_MODEL`, `CAMERA_MODEL`):
  [robot_models](https://github.com/zacharyyamaoka/robot_models).
- The like_keras components themselves (`ServoComponent`, `CameraComponent`): robot_components.
- A vendor's firmware twin and real backend: each `driver_<maker>` package.
- The hardware interface of a whole cell (its shared world, bus and clock): the deployment, never a part.
- Starting, stopping and watching a device's deployment: like_keras' CLI, `lk start | stop | status <device>`
  (CONTRACT A79). robot_drivers only resolves the device to its deployed driver (`robot_drivers.launcher:target`, the
  `like_keras.targets` entry point); `robot-drivers launch / owner / owners` are gone (docs/peps/0006, "superseded").
<!-- --8<-- [end:scope] -->

## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/robot_drivers/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/robot_drivers/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/robot_drivers/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/robot_drivers/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/robot_drivers/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/robot_drivers/peps/) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/robot_drivers/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0008 · The protocol is the contract: ServoDriver-style protocols derive their Contract, utilities are protocol methods, check() and DriverTests are the test entry](docs/peps/0008-the-protocol-is-the-contract-servodriver-style-protocols.md) — proposed, 2026-12-11
- [0007 · RobotDx may call robot-drivers launch on a user's press, and reads each contract's page and utilities from a generated contracts.json](docs/peps/0007-robotdx-may-call-robot-drivers-launch-on-a.md) — accepted, 2026-12-11
- [0006 · The Component Launcher is robot_drivers' registry driving udev and systemd, and a driver provides one owner builder](docs/peps/0006-the-component-launcher-is-robot-drivers-registry-driving.md) — superseded, 2026-12-11
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the contract vocabulary, the inner contracts and the models a twin runs on |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | every message a driver reads, is commanded with and is configured with |
| robot-components | ours | the Protocol each driver satisfies (D3, driver_protocols.py loaded by path, no like_keras); the deprecated component shim (optional extra `component`) |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
| Project | Uses it for |
|---|---|
| [driver-iot-relay](https://zacharyyamaoka.github.io/driver-iot-relay/) | SWITCH_LIGHT, SWITCH_PAGE, the conformance suite, the D1 ladder and the D3 component (PEP 0003) |
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## License

MIT
