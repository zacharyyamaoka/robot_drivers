# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not
written here may change.

```mermaid
flowchart LR
  driver([A driver: any object answering one part type's protocol]) --> rulers[DriverRulers D0-D3]
  spec([A DriverSpec: contract, twin factory, replay, inner model, codec]) --> rulers
  rulers --> verdict([A verdict per rung])
  spec --> component([A component built by robot_components])
  spec --> ledger([A ledger row: robot-drivers status])
  rulers -.-> refused{{Refuses: no twin backend, twin off the standard model, lossy codec, moving a real part}}
```

## In

- A **driver**: any object answering one part type's protocol (`robot_drivers.Servo`, `Camera`, ...): `read()`,
  `command()` for an actuator, `status()`, `diagnostics()`, `settings()` / `configure()`, `utilities()` / `run()`,
  `close()` (robot_models PEP 0005, now here).
- A **`DriverSpec`**: the driver as the rulers see it: its contract, a factory per backend (`"twin"` required), its
  recorded sessions, the standard model its twin runs on (`inner`), its D1 codec (`messages`).

## Out

- A verdict per rung: `DriverRulers` collects the D0-D3 tests for the spec (`robot_drivers.ladder.LEVELS`).
- A like_keras component around the driver: robot_components builds it (`robot_components.component`; `robot_drivers.component` is its deprecated shim).
- A ledger row per declared driver (`robot-drivers status`).

## Refuses (and says why)

- A `DriverSpec` with no `"twin"` backend (ValueError at construction): every driver has a twin.
- A servo or camera driver whose twin does not run on the standard robot_models model of its type
  (`test_the_twin_runs_on_the_standard_model` FAILS, naming what to declare).
- A codec that loses a field of a standard message (`test_d1_*` FAILS, naming the sample).
- Pointing the conformance suite at a part that is not `simulated` for any check that moves, interrupts or changes it.
