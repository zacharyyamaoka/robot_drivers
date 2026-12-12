# Read the registry

```mermaid
flowchart LR
  tomls[(~/*/robot-driver.toml)] --> cli[robot-drivers]
  cli --> status[status: last ledger]
  cli --> run[status --run: run each driver's rulers]
  cli --> check[check: exit 1 on a wrong declaration]
  cli --> match[match / add: which driver claims a plugged device]
  run --> ledger[(docs/registry/ledger.json)]
  status --> ledger
```

```text
robot-drivers status                                  # the last ledger, one block per driver
robot-drivers status --json                           # the ledger itself (docs/registry/ledger.json)
robot-drivers status --run --hardware-off 2026-12-11  # run every declared driver's rulers now; rig rungs read "hardware off"
robot-drivers check [<repo> ...]                      # the gate: exit 1 on any wrong declaration (no repo = every driver)
robot-drivers add <repo> --from-device 1-3            # write a [[driver.match]] for a plugged device (sysfs only)
robot-drivers match [<device> ...]                    # which driver claims each plugged device, and how strongly
robot-drivers descriptions --check                    # driver_descriptions.json (every type's page + utilities) equals the code
robot-drivers descriptions --write                    # regenerate it after changing a protocol, a page or a utility
```

`driver_descriptions.json` ships inside the wheel (`robot_drivers/driver_descriptions.json`), with a copy under its old
name `contracts.json` (a symlink in the checkout; `robot-drivers contracts --check` still works). RobotDx reads it from a driver's own env to draw a
device's page and offer its standard utilities before any owner runs, without importing anything
([PEP 0007](../peps/0007-robotdx-may-call-robot-drivers-launch-on-a.md)). `check` and CI fail on a stale copy.

Adding a device and updating a driver have one path each: [Add a new device, update a driver](add-a-device.md).

`--run` reads every `~/*/robot-driver.toml`, runs each driver's declared rulers in its own environment with this
package on top, behind the no-device sandbox, and writes the ledger the [registry page](../registry/index.md) shows.
