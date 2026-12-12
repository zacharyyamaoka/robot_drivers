---
type: decision
id: "0007"
title: "RobotDx may call robot-drivers launch on a user's press, and reads each contract's page and utilities from a generated contracts.json"
package: robot-drivers
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0005-a-driver-registers-its-devices-as-static-driver]]", "[[0006-the-component-launcher-is-robot-drivers-registry-driving]]", "[[Decisions/io-monitor/0015-robotdx-reads-the-driver-registry-from-robot-driver|io-monitor 0015]]"]
tags: [decision]
---

# 0007 · RobotDx may call `robot-drivers launch` on a user's press, and reads each contract's page and utilities from a generated `contracts.json`

- **Status:** accepted, 2026-12-11.
- **Supersedes one line of [PEP 0006](0006-the-component-launcher-is-robot-drivers-registry-driving.md):** its io-monitor
  seam says RobotDx "never calls `launch`" and has no "start owner" button. That line no longer holds for a person's
  press. Everything else in 0006 stands.

## Context

RobotDx (io-monitor) showed nothing useful for a device until an owner process was attached to it: no page, and no
utilities beyond the host's own. The goal set on 2026-12-11 had three parts:

- (a) RobotDx shows a device's page from its contract before any owner runs;
- (b) utilities = the contract's standard ones, plus the driver's live list (cached per driver and version, greyed with a
  "Start owner" button when the owner is down), plus the registry's owner-free ones;
- (c) pressing a utility when no owner runs makes RobotDx start the owner (the launcher's attach-or-start), then run it.

Zach approved it on 2026-12-11, in the RobotDx device-pages chat:

> "Ok I completley agree, please dispatch sub agents to build this all out"

Part (c) contradicts PEP 0006, which kept RobotDx a read-only observer that "never calls `launch`". Parts (a) and (b)
need each contract's page and standard utilities somewhere RobotDx can read them, and RobotDx imports no driver and no
robot_drivers (io-monitor PEP 0015 removed its last probe subprocess).

## Options

For (c):

1. **RobotDx calls `robot-drivers launch <device>` on a person's confirmed press (chosen).** The launcher stays the only
   thing that starts owners (PEP 0006's one mechanism). RobotDx runs its CLI as a subprocess in robot_drivers' env, so it
   still imports nothing. A dry run never starts an owner; it only says `will_start_owner`.
2. **Keep 0006: RobotDx never starts an owner, and tells the person the command to run.** Lost: it is the extra step Zach
   asked to remove, and the press already goes through RobotDx's confirm flow.
3. **RobotDx starts the owner itself (`systemctl --user start lk-owner@<name>`).** Lost: a second way to start owners,
   which bypasses the launcher's plan (first wins, replace only on a deliberate launch).

For the page and utilities of (a) and (b):

1. **A generated `robot_drivers/contracts.json` shipped in the wheel (chosen).** RobotDx reads it with `json` from the
   driver's own env (`<driver>/.venv/lib/python3.*/site-packages/robot_drivers/contracts.json`), which is exactly the
   robot_drivers version the driver pins. While a driver's pin predates the file, RobotDx falls back to the
   robot_drivers checkout's copy and says so.
2. **Run a probe in the driver's env that imports robot_drivers and prints the pages.** Lost: io-monitor PEP 0015 just
   removed the probe subprocess; this would add it back.
3. **Copy the pages into io-monitor.** Lost: a second definition of every page that drifts.

## Decision

- RobotDx may run `robot-drivers launch <device_key>` when a person confirms a utility (or the "Start owner" button) on a
  device with no owner. The last stdout line is the address it attaches to. A non-zero exit becomes a `LaunchRefused`
  refusal carrying the last stderr line. While `robot-drivers launch --help` fails (the launcher has not landed), RobotDx
  refuses with `NoLauncher` and names the owner hint. RobotDx still never opens a device itself.
- `src/robot_drivers/catalog.py` (`build`, `write`, `check`) generates `src/robot_drivers/contracts.json`
  (`robot-drivers-contracts/1`): per contract, its key, part type, kind, page (`robot_drivers.page.page_json`, the single
  encoder, moved here from driver_computer's `pages.py`) and its standard utilities with all four fields, resolved from
  each contract module's `UTILITIES`. `robot-drivers contracts --write | --check` keeps it current; `--check` is in CI and
  in `robot-drivers check`.
- `robot-driver.toml` (schema 2) gains, additively: on `[[driver.match]]`, `contract` (default: the one part type) and
  `children`; on `[[driver.utility]]`, `exclusive`, `contract` and `module`. `robot-drivers check` makes `contract` and
  `children` known contracts, `exclusive` imply `needs_owner = false`, an owner-free utility name a `module` that imports
  in the driver's env behind the no-device sandbox, and a standard name (check_comms / reset / identify) never appear in
  TOML, because it comes from the contract.

## Consequences

- A device shows its contract's page and standard utilities the moment the registry claims it, before any owner runs.
- One press can start a process. That is accepted because it goes through the same dry-run, token and confirm flow as
  every RobotDx action, and only a confirmed run calls `launch`.
- A stale `contracts.json` would ship stale pages, so the gate checks it. A driver must bump its robot_drivers pin to
  carry a newer catalog in its env. Until it does, RobotDx reads the checkout copy and labels it.
- Evidence: `tests/test_catalog.py` (the committed file equals `build()`, every utility resolves, `page_json` equals
  driver_computer's copy for COMPUTE, the file ships in the wheel) and the schema-2 additions in
  `tests/test_device_registry.py`.

## Amendments

### 2026-12-11 · `robot-drivers launch` is gone: RobotDx calls `lk start / stop / status`

The lifecycle moved to like_keras (CONTRACT §15 A79; [0006](0006-the-component-launcher-is-robot-drivers-registry-driving.md)
amendment "superseded"). RobotDx runs `lk status --json`, `lk start <device>` and `lk stop <device>` as subprocesses
(`/home/bam/robot_drivers/.venv/bin/lk`, the env where robot_drivers registers its device resolver); exit 0 done, 3 already
running (attach to the address), 11 refused (the `why`). It still never imports driver code. Undo: `git revert` this commit.
