---
type: decision
id: "0008"
title: "The protocol is the contract: ServoDriver-style protocols derive their Contract, utilities are protocol methods, check() and DriverTests are the test entry"
package: robot-drivers
status: proposed
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0004-every-foc-driver-is-one-type-the-servo]]", "[[0007-robotdx-may-call-robot-drivers-launch-on-a]]"]
tags: [decision]
---

# 0008 · The protocol is the contract: `ServoDriver`-style protocols derive their `Contract`, utilities are protocol methods, `check()` and `DriverTests` are the test entry

- **Status:** proposed, 2026-12-11 — proposal B of `reports/api-proposal-2026-12-11.html`, built on branch
  `lane/api-protocol-is-contract`; not merged until Zach picks it.

## Context

Zach, 2026-12-11: "I think instead of like servo all capitals, we should just call like it a servo driver... isn't the
protocol literally the contract?" Measured the same day: the hand-written `Contract` repeated what 7 of 16 protocols
already said in their type hints, and was the only place the truth lived for the other 9 (one generic `Camera[Frame]`
whose read type was a TypeVar; computer-part protocols with `settings()` typed `Any`). Later the same day: utilities
become real methods on the protocol, not a `utilities=` argument.

## Options

- **A · Rename and re-document only** (`Servo` → `ServoDriver`, `Ideal*` → `Generic*Driver`). Lost: the
  protocol/contract duplication stays, and the quick start still needs `SERVO` + `Case`.
- **B · The protocol is the contract** (chosen).
- **C · Methods on the protocol class** (`ServoDriver.check(make)`). Lost: anything defined on a Protocol is a member
  every driver must implement, so it needs a metaclass carrying behaviour; clever, not stock.
- **No decorator, `contract_of(protocol)` plus a page registry.** Lost: the part type, kind and page have no home in a
  method, so a registry keyed by protocol would be a second hand-kept table, the duplication this removes.

## Decision

- Each part type's protocol is `<Type>Driver` (`robot_drivers/servo.py` `ServoDriver`, …), one per camera kind
  (`RgbCameraDriver`, `RgbdCameraDriver`, `HyperspectralCameraDriver` over the shared `CameraDriver` calls), and typed
  `settings()` / `configure()` on the computer parts.
- `@driver_type(part_type, *, page=None, kind="")` (`robot_drivers/driver_type.py`) derives the robot_models
  `Contract` from the protocol body (`read()` return, `settings()` return, `command()` argument, the `@utility`
  methods) and stores it as `Protocol.__contract__`. `SERVO`, `CAMERA_RGBD`, … are now `ServoDriver.__contract__`, …,
  equal field by field to the hand-written ones except the one rename below (`tests/test_protocol_is_contract.py`).
- Each standard utility is a public protocol method marked `@utility(title=, effect=, summary=)`; the Contract's
  utility tuple and each module's `UTILITIES` are derived from them. robot_models' `PartBase` answers them as
  methods (`driver.identify()` == `driver.run("identify")`; robot_models PEP 0016, branch
  `lane/partbase-utility-methods`, which this branch needs); `run()` stays the path RobotDx and the components call.
- The standard utility `reset` is `reboot` ("Reboot…"), RobotDx's word for restarting a device (its own `reset` is
  its recovery ladder; on the inner-model seam `reset()` means back to the built sim state). `run("reset")` still
  works, warning; a driver's `_reset` still implements it. `contracts.json` changed only in that name and title.
- A small metaclass (`DriverTypeMeta`, set by the decorator) keeps `__contract__` out of the members a driver must
  carry, so a protocol extending a driver type (`FocDriver(ServoDriver, Protocol)`) still matches its drivers.
- Stock drivers are `Generic<Type>Driver` (`robot_drivers/ideal.py`); `GenericServoDriver` is the FOC driver with the
  ideal M0 model by default, `model=` swaps the physics. `GenericFOCDriver` and `FocDriver` stay (PEP 0004).
- `check(protocol, make) -> Report` (`robot_drivers/report.py`) and `robot_drivers.testing.DriverTests` are the test
  entry; `Case` / `run_case`, `DriverSpec` / `DriverRulers` keep working underneath.
- Every old name still imports; renamed classes warn (`DeprecationWarning`) with their new name.

## Consequences

- One name per idea; a mismatch between a protocol's hints and its Contract is impossible.
- Utility methods are protocol members; every driver built on robot_models' `PartBase` has them from the base
  (robot_models PEP 0016), so no driver repo edits to conform. The two branches land together, robot_models first.
- Readers of `contracts.json` or of a utility's name (RobotDx, robot_components' describe) see `reboot` where they saw
  `reset`.
- Downstream repos migrate names at their own pace; the deprecation warnings tell them what to change.
