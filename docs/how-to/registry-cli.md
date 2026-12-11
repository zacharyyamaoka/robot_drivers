# Read the registry

```text
robot-drivers status                                  # the last ledger, one block per driver
robot-drivers status --json                           # the ledger itself (docs/registry/ledger.json)
robot-drivers status --run --hardware-off 2026-12-11  # run every declared driver's rulers now; rig rungs read "hardware off"
```

`--run` reads every `~/*/robot-driver.toml`, runs each driver's declared rulers in its own environment with this
package on top, behind the no-device sandbox, and writes the ledger the [registry page](../registry/index.md) shows.
