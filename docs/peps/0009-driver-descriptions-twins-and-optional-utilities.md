---
type: decision
id: "0009"
title: "A driver type's Contract is its DriverDescription; ServoTwin names the twin seam per part type; the research note's utilities are optional protocol utilities"
package: robot-drivers
status: proposed
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0004-every-foc-driver-is-one-type-the-servo]]", "[[0007-robotdx-may-call-robot-drivers-launch-on-a]]", "[[0008-the-protocol-is-the-contract-servodriver-style-protocols]]"]
tags: [decision]
---

# 0009 · `DriverDescription`, `ServoTwin`, optional utilities

- **Status:** proposed, 2026-12-11 — built on an agent branch after PEP 0008 landed; not merged until Zach picks it.

## Context

Zach, 2026-12-11, after PEP 0008: the Contract is "just serializing the protocol as raw data"; "each driver type uses
the same robot_models physics on its twin backend; custom models you can do manually"; and the utility list in
`docs/research/driver-utilities-2026-12-11.md` (startup, open_console, the CAN bus's scan_ids / stop_all, the servo's
clear_faults / set_zero).

## Options

The alternatives this record itself names as lost (each is spelled out under the Decision item it belongs to):

- Rename the class inside robot_models now, instead of aliasing `Contract` as `DriverDescription` here.
- Keep only `FocDriver`, instead of a per-type twin seam (`ServoTwin`, `CameraTwin`).
- Required utilities; new check columns; `startup` / `open_console` as methods on all sixteen protocols, instead of
  optional utilities declared on the protocol.

## Decision

1. **`describe(protocol) -> DriverDescription`.** `DriverDescription` is robot_models' `Contract` under that name
   (`robot_drivers.driver_type`); `robot_drivers.Contract` still imports, warning. The catalog is
   `driver_descriptions.json`; `contracts.json` stays as a symlink (a copy in the wheel) with the same schema, so RobotDx
   keeps reading it. `robot-drivers descriptions --check`; `contracts` still works.
   *Lost:* renaming the class inside robot_models now (a cross-repo change every reader of `Contract` would take at
   once; left for its own PR).
2. **`ServoTwin(ServoDriver)` adds `model: JointModel`** (`robot_drivers.twin`), a `@driver_type`, so
   `check(ServoTwin, make)` runs the servo suite and demands the model. `FocDriver` extends it; `CameraTwin` is the
   camera's analogue (`model: CameraModelPart`); `TWINS` keys equal `INNER_SEAMS`. *Lost:* keeping only `FocDriver`
   (a firmware word for what is a per-type seam; a vendor twin and the generic driver could not share one check).
3. **Optional utilities.** `@utility(..., optional=True)` declares a type's extra on its protocol, next to its calls
   (`ServoDriver.clear_faults` / `set_zero`, `CanBusDriver.scan_ids` / `stop_all`); `startup` and `open_console` are the
   common ones (`COMMON_UTILITIES`), offered through the `StandardUtilities` mixin every `Generic<Type>Driver` has.
   An optional utility is never a protocol member (`DriverTypeMeta` drops it), never in the description's required
   `utilities`; the catalog lists them under `optional_utilities`. `check_utilities` judges each one a driver offers
   (declared side effect and title; on a simulated part: startup idempotent, set_zero reading zero, the rest ok).
   `startup` never moves; `auto_startup` runs only its query steps unless the deployment opts in. `open_console` is
   data, `Console(tool, argv)`, titled "Open console (tool)".
   *Lost:* required utilities (every driver repo would stop conforming until it implemented six methods); new check
   columns (every driver's matrix and the quick start's "15 pass" would change for drivers that offer none);
   `startup` / `open_console` as methods on all sixteen protocols (the duplication PEP 0008 removed).

## Consequences

- No driver repo changes to stay conforming; one that adds an optional utility is checked on it automatically.
- robot_models needs no change: `open_console` is not one of its `STANDARD_TITLES`, so the bracketed title passes its
  `Utility` check as is; robot_drivers' conformance enforces "Open console (tool)".
- Wiring `auto_startup` into the launcher, and a deployment's opt-in flag in `robot-driver.toml`, is next.
