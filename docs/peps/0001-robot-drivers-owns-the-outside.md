---
type: decision
id: "0001"
title: "robot_drivers owns the OUTSIDE of every part (driver protocols, generic drivers, the D0-D4 rulers); robot_models keeps only the inside"
package: robot-drivers
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[Decisions/robot_models/0005-part-outsides|robot_models 0005]]", "[[Decisions/robot_models/0008-a-twin-copies-software-a-model-approximates-physics|robot_models 0008]]", "[[Decisions/robot_models/0011-the-inner-seam-between-a-firmware-twin-and|robot_models 0011]]", "[[Decisions/robot_models/0012-every-part-type-has-one-stock-generic-driver|robot_models 0012]]", "[[Decisions/robot_models/0013-a-contract-is-a-typed-function-signature-contract|robot_models 0013]]", "[[Decisions/robot_models/0014-the-outside-moved-to-robot-drivers|robot_models 0014]]"]
tags: [decision]
---

# 0001 · robot_drivers owns the OUTSIDE of every part; robot_models keeps only the inside

- **Status:** accepted, 2026-12-10.
- **Ask:** Zach, 2026-12-10: "I am proposing a new robot_drivers package. we use the types from robot models... we just
  make different protocols for the drivers and the acceptance tests for each of them... anything that implements the
  protocol we can test it via the same thing!"
- **Pointer in robot_models:** its PEP 0014 (the location half of its PEP 0012 is superseded by this record).

## Context

robot_models grew two jobs. Its INSIDE: the physics models of each part type (ladders M0..Mn) and the inner contracts
a firmware twin pushes on them through (JOINT_MODEL, CAMERA_MODEL; robot_models PEP 0011, 0013). Its OUTSIDE: one
protocol and `Contract` per part type (SERVO, CAMERA_*, GRIPPER, ...; PEP 0005), the stock generic driver per type and
the Ideal parts (PEP 0012), the HardwareInterface adapters, the conformance suite, `DriverSpec` + `DriverRulers`
(PEP 0008) and the replay harness. Every driver package (driver_moteus, driver_realsense, driver_obsbot,
driver_computer) imported the outside from a package named for models, and each driver README re-typed the D0-D4
success ladder as prose.

Three more calls from Zach the same day, folded into this record:

1. **robot_drivers may know about like_keras.** "robot_drivers MAY know about like_keras": a `robot_drivers.component`
   module wraps any driver as a like_keras component. It gets the wrapping from robot_components (its
   `ServoComponent`, `CameraComponent`, `RgbdCameraComponent`), and falls back to like_keras' generated
   `part_component` for a type robot_components has no class for yet. That is the D3 rung, done once for every driver.
2. **Every driver MUST have a twin backend, and the twin runs on the standard robot_models model of its part type**
   (SERVO -> a JOINT_MODEL part over a robot_models joint model, CAMERA -> a CAMERA_MODEL part). A protocol
   requirement with a ruler: a driver without one fails.
3. **The chain**: RobotModel (robot_models) -> `<Vendor>Driver` (e.g. driver_moteus' servo part, whose twin backend runs
   on a RobotModel) -> RobotDriver (this package's protocol per part type) -> RobotComponent (like_keras, by
   robot_components). RobotPart (robotparts: the datasheet, the SKU, the sources) sits above all of it; it is not in
   this package.
4. **A part stops at its component** (`part.component(backend=real|twin)`). The hardware interface is per
   deployment / system, not per part, because it owns the shared world, the bus and the clock. So robot_drivers never
   grows a part-level `to_hardware_interface()`.

## Options

1. **Keep the outside in robot_models.** Lost: "robot_models" keeps meaning two things; every driver depends on a
   models package for its protocol; the rulers can never know about like_keras without robot_models depending on it.
2. **A new package that owns the outside and imports robot_models (chosen).** robot_models stays the inside; the
   import edge runs one way.
3. **Split by contract file into the driver packages.** Lost: the generic driver and the conformance suite are shared
   by every driver (the reason PEP 0008 made the rulers shared at all).

## Decision

- **Here** (`robot_drivers.<module>`, same module names as before): the outside contracts `servo`, `camera`, `gripper`,
  `conveyor`, `encoder`, `can_bus`, `compute`, `computer_parts`, `triggered_camera`; `page` / `pages` (what a viewer
  shows per type, PEP 0007) and `by_type`; the rulers `conformance`, `driver_spec`, `driver_rulers`, `replay`; the
  stock drivers `generic`, `generic_spec`, `ideal`, `adapters`. New: `ladder` (D0-D4 as code) and `component` (D3).
- **Stays in robot_models**: every model; `interfaces.core` (Contract, Part, Utility, the settings rules: the
  vocabulary both sides speak), `interfaces.base` (PartBase, ActuatorBase: the inner parts are built on them),
  `interfaces.signatures`, `joint_model`, `camera_model` (the inner contracts), and `backlash_transmission` (a gear
  model applied at a HardwareInterface, not a part outside).
- **Ideal* parts are here.** By their imports they are the generic driver (here) over the M0 models (robot_models):
  robot_models PEP 0012 made them exactly that, so they sit with the driver, and a model never needs them.
- **No import cycle.** robot_drivers imports robot_models; robot_models never imports robot_drivers at import time.
  The old paths (`robot_models.interfaces.SERVO`, `robot_models.interfaces.conformance`, ...) still work as deprecated
  aliases that resolve lazily to this package's very objects (robot_models `interfaces/_moved.py`). Importers migrate
  later; the aliases go when none is left.
- **The ladder** (`robot_drivers.ladder.LEVELS`), run by `DriverRulers` for every level that can run off the device:

  | level | ruler | off the device |
  |---|---|---|
  | D0 vendor only | the driver's own gated example | skipped, saying why |
  | D1 our driver | `test_d1_messages_round_trip`, `test_d1_covers_the_standard_messages`, `test_d1_a_lossy_codec_fails` over `DriverSpec.messages` (a `MessageCodec`); the standard set is `standard_messages(contract)`: read, command, settings (+ CameraInfo) | skipped until the driver declares its codec |
  | D2 firmware twin | conformance on the twin, the recorded-session replay, the deaf twin held red | yes |
  | D2 twin on the standard model | `test_the_twin_runs_on_the_standard_model` (FAILS without `DriverSpec.inner` for a servo or camera), `test_inner_model_conformance` | yes |
  | D3 like_keras component | `test_d3_like_keras_component` (`component.check_component`) | yes |
  | D4 RobotDx | io-diagnostics' host | skipped, saying why |

## Consequences

- A driver's `tests/test_driver_rulers.py` imports `robot_drivers.driver_rulers.DriverRulers`; one class still adopts
  every rung, and new rungs reach every driver with no driver edit.
- A driver whose `DriverSpec` has no `inner` now fails D2-twin (by design). The ruler test that called such a spec
  "good" now declares its model (`tests/test_driver_rulers.py`).
- `import robot_drivers` loads robot_models and robot_msgs only; `robot_drivers.component` loads like_keras and
  robot_components on use.
- Left: robot_drivers has no remote yet, so consumers use a local path source and CI of public repos cannot fetch it
  (publishing it is Zach's call); the driver packages and the other importers (like_keras, robot_components, sim2real,
  io-diagnostics, robotparts, robot_diagnostics) still use the old paths through the aliases; the package_template's
  driver kind still names `robot_models.interfaces`.

## Amendments

- **2026-12-11 · the component wrapping moved to robot_components.** Zach: "robot component almost has like the registry of robot components that you can add to the system ... everything else is just really kind of like pure functional standard library. And then we only add the asynchronous stuff ... right at the end". The "driver -> its part type's like_keras component" step (`component`, `COMPONENT_CLASS`) is now `robot_components.component` / `robot_components.registry` (robot_components PEP 0002 amendment 2026-12-11), with the same dispatch (settings type + kind). `robot_drivers.component` stays as a deprecated shim (`component`, `COMPONENT_CLASS`, `contract_of`, `check_component`) so the driver repos and io-monitor keep working unedited; remove it once none imports it. robot_drivers is plain Python: no module imports like_keras or robot_components at module level (`tests/test_plain_python.py`, held red on planted violations); the launcher imports both lazily, only when it builds an owner.
- **2026-12-11 · the driver ladder ends at the protocol (D0-D3).** Zach: "the driver run kind of ends once you wrap it with the driver protocol ... The driver shouldn't really depend on the component stuff ... it's not really up for the driver to have to focus on getting the components to show up in robot.dx either then. That is part of this job ... more Unix philosophy"; "all the drivers need to do now is ... make sure they work alone, make sure they can twin each other, and ... work through the protocol". D3 is now "protocol": `ladder.check_protocol(driver, contract)` (`DriverRulers.test_d3_protocol`) checks the twin against its part type's Protocol in `robot_components.driver_protocols` (every call and attribute, `status()` / `settings()` / `read()` / `utilities()` answering with the contract's types; behaviour stays D2's conformance). D4 is gone. WHY driver_protocols.py loaded by path rather than robot_components as a dependency: it is stdlib + robot_msgs, while `import robot_components` pulls like_keras, robot_state_machine and robot_diagnostics into every driver package; robot_components stays the optional extra `component`, and without it D3 skips naming the extra. The old D3 (the driver inside its like_keras component) and D4 (RobotDx fills every tab) are robot_components' component ladder C0 wraps / C1 ports / C2 RobotDx (`robot_components.ladder.ComponentRulers`), run per component type there. Registry rungs end at D3 (`tests/test_ladder_ends_at_protocol.py`). Left: the driver repos' own `test_d3_*` component tests still run through the `robot_drivers.component` shim; move them to `ComponentRulers` or drop them there.
