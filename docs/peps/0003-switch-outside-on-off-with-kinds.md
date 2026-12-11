---
type: decision
id: "0003"
title: "The switch outside is one part type with kinds (light now), on/off only, with a watchdog setting and like_keras' re-send keep-alive"
package: robot-drivers
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0001-robot-drivers-owns-the-outside]]", "[[Decisions/robot_models/0013-a-contract-is-a-typed-function-signature-contract|robot_models 0013]]", "[[Decisions/robot_models/0014-the-outside-moved-to-robot-drivers|robot_models 0014]]"]
tags: [decision]
---

# 0003 · The switch outside: one part type with kinds, on/off only, a watchdog setting, re-send as keep-alive

- **Status:** accepted, 2026-12-10 (the four calls below were made before the build; this record writes them down).
- **Asked by:** driver_iot_relay's proposal `docs/proposals/robot-models-light-contract.md` (Milestone 1, hyper box
  halogens: 8 x 150 W behind a Digital Loggers IoT Power Relay v2 and an Arduino running `relay_serial`).
- **Ruler:** `tests/test_switch_contract.py`, committed before the code it judges (e381b2f).

## Context

Every device in the pilot cell must be readable and commandable through part -> like_keras component -> RobotDx page.
The hyper box's halogens had no part type: no contract here, no on/off message in robot_msgs, no read or command rule
in the conformance suite, so driver_iot_relay carried a private `LIGHT` contract with Python-typed ports the attach
socket cannot carry, and wrote the two missing conformance rules itself.

Zach, 2026-12-03, on the relay: "the object here is a hardware relay. so its very simple interface just supports on
and off".

## Options

1. **A `light` part type.** Lost: the same relay boards will switch a vacuum and an air valve; each would be a new
   outside with the same three messages, page and rules.
2. **A `relay` part type.** Lost: it names the transport, not the load; a solid-state switch or a smart plug is the same
   outside.
3. **A `switch` part type with kinds** (chosen), the way cameras are one outside with kinds (`camera/rgb`,
   `camera/rgbd`, `camera/hyperspectral`): `switch/light` now, `switch/vacuum`, `switch/air_valve` later.

## Decision

1. **`switch` with kinds.** `robot_drivers.switch`: the `Switch` protocol (with a `kind` attribute, as `Camera`),
   `SWITCH_KINDS = ("light",)`, `SWITCH_LIGHT = Contract("switch", ..., kind="light")`, key `switch/light`.
   `component.contract_of` resolves a part by its settings type and its `kind`, as for a camera. `by_type` maps the part
   type `light` to it, as `depth_camera` maps to `camera/rgbd`.
2. **On/off only.** robot_msgs 0.35 `SwitchCommand(name, on, header)` / `SwitchState(name, on, header)`: one name, `on`
   a bool. No level, no colour: the halogens are on/off. A `level` (0..1) can be added later without breaking `on`.
3. **The watchdog is an outside setting.** robot_msgs 0.35 `SwitchSettings(watchdog_timeout)`: s, 0 = latched, None =
   unsupported. It is a robot_msgs message, re-exported here as `ServoSettings` is, so like_keras records the settings
   ports and a driver's D1 codec converts all three messages. The dead-man is what stops lit halogens over a still
   belt (hyper_rgb incident 2026-11-15), so it belongs on the outside, not hidden in a driver.
4. **Retract keeps like_keras' rule: re-send the last command.** like_keras keeps re-sending a non-servo actuator's
   last command after its writer leaves. Under a watchdog that re-send IS the keep-alive: the lamps stay on while the
   deployment runs and go dark when it dies (the re-send stops, the board's watchdog fires). Switching off on retract
   was the alternative: safer for halogens, worse for an always-on work light, and not needed once the watchdog is set.

The inside: every twin runs on robot_models' standard switch model (robot_models 0.11, PEP 0001's rule): the typed
signature `signatures.switch_model(command | None, /, *, dt_s, switching) -> SwitchState` (robot_models PEP 0013 style,
inner contract `SWITCH_MODEL` in `INNER_CONTRACTS`), stepped by `SteppedSwitch`, with the watchdog in the model: any
command is the keep-alive; `watchdog_timeout` with no command switches it off; 0 never times out. `IdealSwitch`
(`ideal.py`) is that model behind the outside: each `command()` and each `read()` is one `period_s` tick (a read is a
tick with no command, which is what a watchdog counts). Utilities: check_comms, reset (off, stored settings), identify
(flash: flip for one second, then put it back). Page: `pages.SWITCH_PAGE` (State, Command, Settings). Conformance:
`_switch_read` (named for the part, `on` a bool; the suite's own rule that stamps never go back) and `_switch_command`
(on/off/on reads back as asked; another part's name refused), for `switch/light` and the inner `switch_model`.

## Consequences

- driver_iot_relay drops its private contract and imports this one; its `LightPart` passes `check_read` and
  `check_command` from the suite instead of writing them, and runs its twin on `SteppedSwitch`.
- A vacuum or an air valve is one more kind (`SWITCH_KINDS`, one `Contract(..., kind=...)`, one `by_type` row); the
  messages, page, rules and model are reused.
- An IdealSwitch's `read()` advances its clock (unlike the other ideal actuators). That is the cost of showing a
  watchdog in a synchronous twin with no clock of its own.
- Not done here: a robot_components class for switches (`component.COMPONENT_CLASS` has none, so a switch goes inside
  like_keras' generated per-contract wrapper, `like_keras.part.part_component`, which is not in the installed
  like_keras today); a stock DriverSpec for the generic switch.
