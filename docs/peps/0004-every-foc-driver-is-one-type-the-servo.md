---
type: decision
id: "0004"
title: "Every FOC driver is one type: the SERVO outside and the joint-model slot inside; GenericFOCDriver and MoteusServoPart are two implementations"
package: robot-drivers
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0002-robot-drivers-owns-the-outside]]", "[[Decisions/robot_models/0013-a-contract-is-a-typed-function-signature-contract|robot_models 0013]]", "[[Decisions/robot_models/0011-the-inner-seam-between-a-firmware-twin-and|robot_models 0011]]"]
tags: [decision]
---

# 0004 · Every FOC driver is one type: SERVO outside, the model slot inside

## Context

`GenericServo` (this package) took its joint model through robot_models' `InnerModel` (PEP 0013): a JOINT_MODEL part,
a stepped callable or a free-running model. driver_moteus' `MoteusServoPart` runs the moteus board's own control loop
in its firmware twin and took its model through a slot of its own (`driver_moteus.joint_model.inner_joint`): a bare
float `JointModel` yes, a part only if it ticked at exactly the twin's physics step, so the same model object did not
plug into both.

Zach, 2026-12-11:

> "All foc drivers are of the type FOC Driver and they have the same outside and inside contract. GenericFOCDriver is
> what it should kinda be called, it is just one possible implementation there."

> "the Moteus driver's firmware twin should have something that is implementing basically exactly what the moteus
> controller is doing, so that it matches ... the generic servo, that's fine to have that be generic ... So we do need
> two, that's fine, they are different code. The issue though is that the driver moteus one needs to be updated to use
> the same model slot."

## Options

1. **One FOC driver class, the vendor as a loop plug-in** (moteus' loop as a `loop=` beside `PdLoop`). Lost: the moteus
   twin copies the board (config table, mode machine, faults, 30 kHz ticks, reply timing), far more than a loop; Zach:
   "we do need two, that's fine, they are different code".
2. **Each driver keeps its own slot, a test checks they accept the same things.** Lost: two slots drift; the call is
   "the same model slot", one function.
3. **A type (`FocDriver`), one slot function (`model_slot`), a shared ruler** (chosen).

## Decision

`robot_drivers.foc`: `FocDriver` is a runtime-checkable Protocol, the SERVO outside (`Servo`) plus `model` (as handed
in), `inner` (robot_models' `InnerModel`) and `period_s`. `model_slot(model, name=, period_s=)` is the one slot: a bare
float `JointModel` goes behind JOINT_MODEL first, anything else is `InnerModel.of(model)`. `own_tick_s(model)` is the
model's own tick (a part's `period_s`) or None for a model the driver clocks.

`GenericServo` is renamed `GenericFOCDriver` (the old name still imports, with a DeprecationWarning) and takes its
model through `model_slot`. driver_moteus' firmware twin takes its model through the same `model_slot`, keeping the
moteus loop as it is; a model with its own tick sets the twin's physics step (whole control ticks per model tick,
refused otherwise), as the generic driver's loop runs once per model tick.

`robot_drivers.foc_rulers.FocDriverRulers` is the shared ruler, contract only: the same seven model objects (bare
rigid, rigid / ladder-rung / MuJoCo parts, `SteppedRigidJoint`, a plain function, `FreeRunning`) into every FOC driver;
SERVO conformance, a held position lands, the driver reads its joint through the slot, reset, a non-model refused.

## Consequences

- Swapping the model under any FOC driver is one argument with the same object; swapping the driver over a model is
  one constructor.
- A real backend answers the same outside, but its inside is the metal: it is a `Servo`, not a `FocDriver`.
- The ruler checks nothing of the firmware between the contracts (gains, tracking shape): that is each driver's own
  fidelity suite (driver_moteus' twin acceptance tests).
- A free-running model is skipped in the SERVO conformance check (that suite drives only the driver, never the world's
  clock); the ruler's drive test runs it on its own clock.
- Evidence: `tests/test_foc_driver.py` (GenericFOCDriver, plus a mutant that ignores its model and fails), driver_moteus
  `tests/test_foc_driver.py` (MoteusServoPart firmware twin).
