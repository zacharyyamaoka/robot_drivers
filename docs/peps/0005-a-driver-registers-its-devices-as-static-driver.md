---
type: decision
id: "0005"
title: "A driver registers its devices as static [[driver.match]] entries in robot-driver.toml (schema 2), and robot-drivers check is the gate"
package: robot-drivers
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0001-robot-drivers-owns-the-outside]]", "[[Decisions/io-diagnostics/0013-a-developer-view-of-the-driver-registry-and|io-diagnostics 0013]]", "[[Decisions/io-diagnostics/0014-robotdx-reads-the-driver-registry-from-robot-driver|io-diagnostics 0014]]"]
tags: [decision]
---

# 0005 · A driver registers its devices as static `[[driver.match]]` entries in robot-driver.toml (schema 2), and `robot-drivers check` is the gate

## Context

Two registries described one thing on 2026-12-11. robot_drivers read each driver repo's `robot-driver.toml` (schema 1:
name, part types, rulers) and graded the D-ladder; RobotDx's Developer view (io-diagnostics PEP 0013) found drivers through
the Python entry-point group `robotparts.drivers` and ran each driver's `.venv/bin/python` to read `discovery.MATCHES`. So
driver_chnspec, driver_hikrobot and driver_iot_relay, which have a `robot-driver.toml` but no entry point, were invisible to
RobotDx, and a driver without a built `.venv` could not be matched.

Zach, 2026-12-11: "it seems what we are doing. is any USB/ethernet device you plug into a computer. we can parse the port,
permissions, etc get all that info. and then we look up in the registery. and then there is basically like a standard way
that it needs to look ... so that in the future all new devices would need to do is basically just like make their drivers,
etc the other informaiton and then add it to the registery in the correct way. I guess we may even want like a CLI to add
it to the registery? similar to udev rules? but ofc you can always manually do it as well type thing? and then perhaps like a
standard way to like update a driver or something?" and "please make this kinda a stable release with a gate".

## Options

1. **Static match list in `robot-driver.toml` (chosen).** The udev rule / Home Assistant `manifest.json` / kernel modalias
   pattern: the claim is data, read with `tomllib` by anyone (RobotDx stays stdlib-only), and matching never imports a driver.
2. **Keep the entry point + `discovery.MATCHES` as the registry** (PEP 0013's source). Lost: it needs each driver's env
   built and imported to answer "who claims this device", it can't see a driver without the entry point, and there were then
   two registries to keep in step.
3. **A central registry file in robot_drivers listing every driver's ids.** Lost: it puts facts about a driver outside the
   driver's repo (vault memory feedback_decentralized_self_description), the opposite of how the ladder already works.
4. **Gate by convention (review) instead of a command.** Lost: a vid:pid-only claim already reached RobotDx once (0483:5740
   is ST's stock Virtual COM Port, 1209:2323 candleLight; both are fdcanusbs on bam-GPU). Home Assistant's `hassfest` is the
   precedent for a validator every integration must pass.

## Decision

- **Schema `robot-driver/2`** adds `[[driver.match]]` per device pattern: `key` (a robot_msgs `address_key` pattern, any
  transport `DeviceAddress` supports; `{hostname}` is this machine's name), and for USB a `manufacturer` and/or `product`
  substring (case-insensitive). `robot-driver/1` still loads and claims nothing. Code: `src/robot_drivers/devices.py`
  (`Match`, `claim`, `read_usb`), `src/robot_drivers/registry.py` (`strict_load`, `load`).
- **Reserved: `[[driver.utility]]`** (optional): robot_models' `Utility` fields (`name`, `title`, `summary`,
  `side_effect`) plus `needs_owner` (bool, default true; false = RobotDx may offer it before attaching to the device's
  owner). The gate type-checks it through robot_models' own `Utility`; no driver fills it yet (another session will), and
  RobotDx's registry rows carry it with `part_types` for the device page.
- **The gate is `robot-drivers check [<repo> ...]`** (`registry.check`), exit 1 on red. Red when: the file is missing,
  empty, not TOML, has an unknown schema / field / key; a `usb:` match carries no manufacturer or product string; the
  driver's own `discovery.MATCHES` / `MATCH_STRINGS` (read in its env behind the no-device sandbox,
  `discovery_probe.py`) disagree with the TOML; or the **plug-in replay** fails: each recorded device under
  `tests/data/plugged/<name>/` (sysfs attribute files) must be claimed by exactly this driver, strongly, and the same ids
  with another vendor's strings must not be claimed. A repo with USB matches and no recorded device is red.
- **The replay is a ladder rung, `D-plug` ("claims its device when plugged")**, hardware-free, shown per driver in the
  ledger and on the registry page.
- **CLI, udev-style:** `robot-drivers add <repo> --from-device <1-3 | /dev/ttyACM0 | can0>` reads the device from sysfs
  only and merges a match + records the replay fixture (analogue `udevadm info -a` → a rule); `robot-drivers match`
  says which driver claims each plugged device and how strongly (analogue `udevadm test`). Hand-editing the TOML is always
  equal to the CLI.
- **Updating a driver is one path:** edit its repo, `robot-drivers check <repo>`, land. The registry is read live; nothing
  is re-registered.
- The `robotparts.drivers` entry point stays: robotparts imports drivers through it. It is no longer the registry.

## Consequences

- RobotDx reads the same files (io-diagnostics PEP 0014) and lists every registered driver, including ones that claim no
  device; its release gate runs `robot-drivers check` over all drivers before a Stable promote.
- A new device costs: write the driver, `robot-drivers add <repo> --from-device <port>` with it plugged in, `check`,
  land (docs/how-to/add-a-device.md).
- Accepted: the TOML and `discovery.MATCHES` are two statements of one fact while drivers keep their discovery module; the
  gate's agreement check is what keeps them one. When a driver's discovery reads its matches from the TOML, that check
  becomes trivially green.
- Evidence: `tests/test_device_registry.py`, one mutation per red kind (written before the code).
