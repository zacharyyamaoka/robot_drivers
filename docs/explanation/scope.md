# Scope

What this package does, and what it leaves to others. Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation"); the docs home includes the marked section.

<!-- --8<-- [start:scope] -->
**Every robot part type gets three things: a protocol, a generic driver, and the tests.**

1. **Protocol** — the outside of a part type: what you send it, what it reports, its settings and utilities. `ServoDriver`, `GripperDriver`, `RgbdCameraDriver`, `ConveyorDriver`, … One protocol per type; it is the whole contract.
2. **Generic driver** — the stock implementation of each protocol. It talks to no hardware (it runs a robot_models physics model) and passes every test. `GenericServoDriver`, `GenericGripperDriver`, …
3. **Tests** — one suite per protocol. Any driver that claims a protocol is judged by the same suite, then climbs the same D0–D3 ladder (vendor SDK → our driver → firmware twin → the protocol); the like_keras component and RobotDx are robot_components' component ladder (C0–C2).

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

## Install from a local checkout

```bash
uv pip install -e /home/bam/robot_drivers
```
