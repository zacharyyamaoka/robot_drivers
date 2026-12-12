# The D-ladder

A driver is not "done" or "not done"; it has climbed some rungs. The D-ladder names them, from the vendor's SDK alone
to the protocol, and each rung has an oracle (what decides it) and a ruler (the test that asks the oracle). The
[registry](../registry/index.md) shows where every declared driver stands, from real runs.

```mermaid
flowchart LR
  d0["<b>D0 · vendor only</b><br/>the maker's SDK alone<br/><i>oracle: the device</i>"] --> d1["<b>D1 · our driver</b><br/>robot_msgs ⇄ vendor types<br/><i>oracle: the round trip</i>"]
  d1 --> d2["<b>D2 · firmware twin</b><br/>a recorded session replays<br/>identically; twin on the<br/>standard robot_models model,<br/>and moves it<br/><i>oracle: the device's replies</i>"]
  d2 --> d3["<b>D3 · protocol</b><br/>satisfies its part type's<br/>Protocol, typed answers<br/><i>oracle: the Protocol</i>"]
  d3 -. "robot_components' ladder" .-> c["C0 wraps · C1 ports · C2 RobotDx"]
```

=== "Table"

    | rung | what | oracle | ruler (in `DriverRulers` / `DriverTests`) | off the device? |
    |---|---|---|---|---|
    | **D0** vendor only | the maker's SDK alone, no wrapping | the device | the driver's own `examples/00_vendor_only.py`, on each claimed device plugged in | no: opt in with `ROBOT_DRIVERS_HARDWARE=1` |
    | **D1** our driver | robot_msgs ⇄ the vendor's types and back, for the type's standard messages | the round trip | `test_d1_messages_round_trip`, `test_d1_covers_the_standard_messages`, `test_d1_a_lossy_codec_fails` | yes |
    | **D2** firmware twin | a recorded real session replays identically (every accept, reject, clamp); the twin runs on robot_models' standard model, and moves it (commanded through the outside, the model inside the running twin is what moves; `read()` reads it) | the device's recorded replies; robot_models' inner contract | `test_twin_conformance`, `test_recorded_sessions_replay_identically`, `test_the_twin_runs_on_the_standard_model`, `test_inner_model_conformance`, `test_the_twin_moves_its_model` | yes |
    | **D3** protocol | the driver satisfies its part type's Protocol, every call answering with the contract's types | the Protocol + the contract | `test_d3_protocol` | yes |

=== "Source"

    ```python title="src/robot_drivers/ladder.py" linenums="60"
    --8<-- "src/robot_drivers/ladder.py:60:77"
    ```

## Why these rungs

- **D0 first, alone.** Before any wrapping, the vendor's own example must work on the device. If it does not, nothing
  above it can, and the problem is the cable, the firmware or the SDK, not our code.
- **D1 is where our words meet theirs.** The driver's codec turns robot_msgs into the vendor's types and back. A codec
  that loses a field (a dropped velocity limit, a rounded timestamp) fails here, on a sample, before it silently
  degrades a robot. `ladder.lossy(codec)` builds a deliberately lossy codec so the ruler is proved to catch one.
- **D2 makes the twin trustworthy.** A twin is only useful if it refuses, accepts and clamps exactly as the device
  does. Replaying a recorded real session and comparing every reply is the oracle; physics accuracy is not compared
  here (that is sim2real's). The [conformance suite](../reference/types/index.md) runs here too, on the twin, the part
  it is safe to move. See [twins and physics](twins.md).
- **D3 ends it at the protocol.** The driver satisfies its type's Protocol with typed answers. That is all a driver
  owes: Zach, 2026-12-11, "the driver run kind of ends once you wrap it with the driver protocol ... The driver
  shouldn't really depend on the component stuff". The like_keras component and RobotDx tabs are robot_components'
  own ladder (C0 wraps, C1 ports, C2 RobotDx).

## How a driver climbs it

One test class runs every rung that can run off the device:

<!-- not run: imports driver_moteus, a separate package -->
```python
from robot_drivers import ServoDriver
from robot_drivers.testing import DriverTests
from driver_moteus import MoteusServoTwin, MOTEUS_CODEC, rigid_hinge

class TestMoteus(DriverTests):
    protocol = ServoDriver                   # D3, and which conformance suite
    twin = lambda: MoteusServoTwin("hinge")  # D2: the suite and the replay run on it
    inner = rigid_hinge                      # D2: the standard robot_models model under the twin
    replay_bundle = "docs/evidence"          # D2: recorded real sessions
    messages = MOTEUS_CODEC                  # D1: robot_msgs <-> moteus, lossless
```

A rung a driver has not declared yet skips **with its reason** ("no D1 codec declared yet"); a rung that must hold
for every driver (the twin on the standard model) fails instead. The how-to: [run DriverTests in your driver's
CI](../how-to/driver-tests-ci.md). The levels as code: [`robot_drivers.ladder`](../reference/ladder.md).
