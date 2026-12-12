# robot-drivers

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**a driver (any part type) in → the same outside contract and the same D0–D3 acceptance ladder out (ending at the protocol)**

The OUTSIDE of every robot part: one protocol per part type (servo, camera, gripper, conveyor, encoder, compute, can bus), the stock generic driver behind each, and the shared driver acceptance ladder (D0 vendor-only to D3 protocol: the ladder ends at the protocol; the like_keras component and RobotDx are robot_components' component ladder, C0–C2). Anything that implements a protocol is tested by the same rulers. The physics models and the inner contracts they answer stay in robot_models.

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
from robot_drivers import SERVO, IdealServo
from robot_drivers.conformance import Case, run_case
from robot_drivers.ladder import LEVELS

case = Case("ideal servo", SERVO, make=lambda: IdealServo("hinge"))
results = [outcome.result for outcome in run_case(case)]
print(results.count("pass"), "checks pass,", results.count("fail"), "fail")

for level in LEVELS:
    print(level.key, level.title)
```

A driver package adopts every rung in one file (`tests/test_driver_rulers.py`):

```text
from robot_drivers.driver_rulers import DriverRulers
from driver_moteus.spec import SPEC          # a robot_drivers.driver_spec.DriverSpec

class TestMoteusRulers(DriverRulers):
    spec = SPEC
```
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- The OUTSIDE of every part type: one protocol and `Contract` per type (`SERVO`, `CAMERA_RGB/RGBD/HYPERSPECTRAL`,
  `GRIPPER`, `CONVEYOR`, `ENCODER`, `COMPUTE` and the computer's parts, `CAN_BUS`).
- The stock generic driver per type (`GenericFOCDriver`, the `FocDriver` type's textbook implementation (docs/peps/0004), and `GenericCamera`) and the `Ideal*` parts (that driver over the M0
  models), the `HardwareInterface*` adapters.
- The acceptance rulers every driver inherits: `conformance` (one suite per type), `DriverRulers` + `DriverSpec`, the
  D0–D3 `ladder` (D3: `check_protocol`, the driver against its part type's `robot_components.driver_protocols`
  Protocol, loaded without like_keras). `component` is a deprecated shim over `robot_components.component`.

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
- [0007 · RobotDx may call robot-drivers launch on a user's press, and reads each contract's page and utilities from a generated contracts.json](docs/peps/0007-robotdx-may-call-robot-drivers-launch-on-a.md) — accepted, 2026-12-11
- [0006 · The Component Launcher is robot_drivers' registry driving udev and systemd, and a driver provides one owner builder](docs/peps/0006-the-component-launcher-is-robot-drivers-registry-driving.md) — superseded, 2026-12-11
- [0005 · A driver registers its devices as static [[driver.match]] entries in robot-driver.toml (schema 2), and robot-drivers check is the gate](docs/peps/0005-a-driver-registers-its-devices-as-static-driver.md) — accepted, 2026-12-11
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
