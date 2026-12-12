---
hide: [navigation, toc]
---

# Driver registry

Every implemented driver and its rung of the D-ladder ([PEP 0002](../peps/0002-robot-drivers-owns-the-outside.md)),
from the last real run of its rulers. Each driver declares itself in its own repo (`robot-driver.toml`); this page only
aggregates and lint-checks. A rung that needs the real rig and could not run reads **skip: hardware off**, never pass.
Regenerate: `robot-drivers status --run` (the [CLI](../how-to/registry-cli.md)); the raw ledger is
[`ledger.json`](ledger.json).

<link rel="stylesheet" href="vendor/data-ui/data-ui.css">
<script type="module" src="vendor/data-ui/data-ui.js"></script>
<data-views id="registry" src="registry.base" style="display:block;height:380px"></data-views>

## The same rows, as text

<!-- registry:table -->

## The rungs

| Rung | What | Ruler |
|---|---|---|
| D-plug | claims its device when plugged: each recorded device (`tests/data/plugged/*/`, sysfs files) is claimed by exactly this driver, strongly, and a same-ids stranger is not | `robot-drivers check` ([PEP 0005](../peps/0005-a-driver-registers-its-devices-as-static-driver.md)), hardware-free |
| D0 | the maker's SDK alone, on the device | the driver's own gated example (needs the rig) |
| D1 | robot_msgs <-> vendor types and back, the type's standard messages | `test_d1_*` over `DriverSpec.messages` |
| D2 | the firmware twin replays recorded real sessions identically | `test_twin_conformance`, `test_recorded_sessions_replay_identically`, ... |
| D2-inner | the twin runs on the standard robot_models model of its type | `test_the_twin_runs_on_the_standard_model`, `test_inner_model_conformance` |
| D3 | protocol: the driver satisfies its part type's Protocol (`robot_components.driver_protocols`), every call answering with the contract's types | `test_d3_protocol` (`ladder.check_protocol`) |

The ladder ends at the protocol (2026-12-11). The driver inside its like_keras component and RobotDx filling every tab
are robot_components' component ladder (C0 wraps, C1 ports, C2 RobotDx; `robot_components.ladder`), run per component
type there. The ledger's older rows still carry D4 columns until the next `robot-drivers status`.
