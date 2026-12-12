---
type: decision
id: "0006"
title: "The Component Launcher is robot_drivers' registry driving udev and systemd, and a driver provides one owner builder"
package: robot-drivers
status: superseded
date: 2026-12-11
decided_by: Claude (Opus 5.5), on Zach's ask
supersedes:
superseded_by: "like_keras CONTRACT §15 A79 (lk run / start / stop / status)"
related: ["[[0007-robotdx-may-call-robot-drivers-launch-on-a]]", "[[0002-robot-drivers-owns-the-outside]]", "[[Decisions/io-monitor/0012-robotdx-reaches-a-part-only-through-its-like|io-monitor 0012]]", "[[Decisions/io-monitor/0013-a-developer-view-of-the-driver-registry-and|io-monitor 0013]]", "[[C - Device Ownership and Attach-or-Launch (Hotplug to Owner Process)]]"]
tags: [decision]
---

# 0006 · The Component Launcher: the driver registry drives udev and systemd; a driver provides one owner builder

- **Status:** superseded 2026-12-11 by like_keras CONTRACT A79 (amendment at the end); was accepted, 2026-12-11, by Claude on Zach's ask (his goal: plug in an fdcanusb, a RealSense or an OBSBOT
  and it comes up). Built the same day; what the build changed is in **Amendments** at the end, never silently above.
- **Numbered 0006, not 0005:** the registry lane (`registry-v2`, acceptance tests `1d694b9`, not landed) is writing this
  repo's next record, so this one skips a number rather than collide with it.

## Context

Zach, daily note 2026-12-11 ("Daily Note - Dec 11 2026", near the end):

> "Ok now we need like a Component Launcher. This is the thing that does that logic like auto component launcher, like
> when you plug it in, how it kinda like will attach, or start and then attach. Think about what the API and seam should
> be here."
>
> "No robotdx just needs to basically like attach to the thing"

Earlier the same day he set the rules this has to keep:

- "we can always assume the latest thing running takes precendence" and "after mabye a brief blimp it can continue its
  just kind alocated in a new place" (the hand-off).
- "agreed that robot DX baseically should just attach".
- "That's how Linux matches drivers to devices." → "great ok we can follow the same pattern".
- "seems we defintly don't need to rebuild anything!"

What already exists or is in flight (read 2026-12-11; this record builds on all of it and adds no second owner
mechanism):

| Piece | Where | State |
|---|---|---|
| Prior-art sweep: one owner per device, udev + systemd user units, name ownership with opt-in replacement, a lock instead of "connect then delete the dead socket" | vault `C - Device Ownership and Attach-or-Launch (Hotplug to Owner Process)` | written |
| The driver registry as data: `[[driver.match]] key / manufacturer / product` in each driver's `robot-driver.toml`; gate `robot-drivers check`; CLI `robot-drivers add / match` modelled on `udevadm` | robot_drivers lane `registry-v2` (`1d694b9`, tests first) | building |
| `MATCH_STRINGS` (fdcanusb claimed on its product string too) | driver_moteus `b758ff0` | on main |
| The owner of one fdcanusb: `adapter_deployment(serial)` builds the adapter's like_keras system (P4: the owner deployment IS the tree); `python -m driver_moteus.owner <serial>` serves it and links `<device key>.sock` to its attach socket; refuses if that name already answers | driver_moteus branch `claude/layout` (`80bcbd6`) | not landed |
| RobotDx attach-only: if `<device key>.sock` answers it reads the owner's description, else the row says "claimed, no owner" (`NoOwner`); it never builds or starts anything | io-monitor lane `canfd-tree` | not landed |
| Developer view: who holds each port (`/proc`), does each attach socket answer; convention "a socket is a device's owner when its file name is the device key" | io-monitor `ae11c42`, PEP 0013 | on main |
| like_keras refuses a second deployment with the same system name; removes a dead one's socket | `like_keras/src/like_keras/attach.py` `Server.__init__` | on main |

Split agreed between the chats that day: the **plug-in chat** (`0da514cf`) owns the owner process (start-or-attach,
udev, systemd, the lock and replace hand-off); the **CANFD chat** owns registry match → tree → pages. The Component
Launcher Zach names here **is the plug-in chat's unbuilt lane**. This record gives it a name, an API, a home and its
seams. It does not start a second one.

## What the Component Launcher is, and is not

**It is** the small piece that, for a device a driver claims, makes sure exactly one owner process runs it and tells
anyone who asks where to attach. Three parts:

1. **Generated rules:** the registry's matches → one udev rules file and one systemd user template unit
   (`lk-owner@.service`). Linux does the watching and the starting.
2. **The owner runner:** `robot-drivers owner <device>`, the unit's command. It finds the claiming driver, takes the
   device's name, calls the driver's builder, starts the deployment, serves it under the device's name, and on unplug or
   stop lets go.
3. **Two verbs and one pure decision:** `launch` (attach-or-start, the "ensure" from earlier), `owners` (who owns what,
   read-only), and `plan()`, the pure function that decides attach / start / refuse.

**It is not:**

- a daemon or a watcher (udev + systemd are);
- a supervisor (systemd's `Restart=` and start limits are);
- a viewer (io-monitor is, and it never starts anything);
- the per-device logic (the driver's builder is);
- the transport or the lock (like_keras is);
- a robot launch-file system (a rig's own `lk.Deployment` stays how a cell starts; it just takes its devices' names).

## Criteria (weights)

- **Gate:** clients only ever attach (RobotDx, scripts, teleop); nothing but the owner opens a device.
- **30%** off-the-shelf: no code of ours does what udev, systemd or the kernel already do.
- **25%** one owner per device under every race (two plug events, a manual launch, a rig deployment, a stray tool).
- **20%** a new driver needs one declaration and one function, zero launcher code.
- **15%** the same address whoever owns it (loose plug-in owner or the rig's deployment), including after a port change.
- **10%** human/AI parity: every action is a CLI verb; stopping stays stock (`systemctl --user stop`).

## Options

### Where it lives

1. **robot_drivers (chosen).** It already owns the registry the launcher reads (`robot-driver.toml`, `robot-drivers
   add / match / check`, the udev-shaped CLI). Every driver depends on it, so the owner runner is already installed in
   every driver's own environment, which is where an owner must run. It is the hardware-domain layer; like_keras is going
   domain-free (lane `domain-free`) and should not learn about USB.
2. **like_keras.** It owns the attach socket and the deployment, so "start or attach" feels native. Lost: matching USB
   devices to drivers and writing udev rules is hardware knowledge, and like_keras is the domain-free communication API.
   Its part is the name lock and the hand-off (below), which every like_keras deployment needs, device or not.
3. **io-monitor (RobotDx).** It already sees every plug. Lost on the gate: it must never open a device, and a launcher
   there makes the viewer the owner again, the exact thing PEP 0012 removed (`component_subscriber.py` used to run the
   component in its own one-component deployment).
4. **Each driver its own (today's `driver_moteus.owner.serve`).** Lost: the refusal check, socket link, signal handling,
   unit file and hand-off would be copied into every driver and drift. The driver keeps only what is its own: the builder.
5. **A new repo `component_launcher`.** Lost for now: three small generated files and two verbs over a registry that
   lives in robot_drivers. If it grows (network devices, remote machines), split it out then, by `git mv`.

### What a driver provides

1. **One builder function, named in the driver's own `robot-driver.toml` (chosen):**
   `owner = "driver_moteus.owner:adapter_deployment"` on the `[[driver.match]]` it serves; the function takes the
   matched device and returns an unstarted `lk.Deployment`. Declared in the driver's repo (decentralized
   self-description), read as data, so the launcher never imports a driver to decide anything.
2. **A whole `serve` entry point per driver (`python -m driver_moteus.owner <serial>`).** Lost: every driver
   re-implements the lifecycle (option 4 above).
3. **A Python entry-point group (`robotparts.owners`).** Lost: finding it means importing in the driver's env; the
   registry is moving to TOML data precisely so matching never imports a driver (registry-v2, PEP 0013's probe).
4. **A ROS 2-style lifecycle node class (configure / activate / deactivate).** Lost: like_keras components already have
   activate / deactivate; a second lifecycle on top would be two state machines for one process.

### How a plug becomes a running owner

1. **udev rule → `SYSTEMD_USER_WANTS` → a user template unit (chosen).** Stock, and the prior-art sweep's first
   recommendation; `systemctl --user start` is already idempotent, so `launch` is one call.
2. **Our own watcher (pyudev monitor loop) that spawns owners.** Lost: rebuilds udev + systemd, and then needs its own
   supervisor, restart policy and logs.
3. **systemd socket activation alone (start the owner on first connect).** Lost as the trigger: nothing connects until
   someone looks, and Zach wants it to "show up in places" on plug. Kept as a later improvement for zero-gap restarts.
4. **io-monitor starts owners on a `DriverMatched` event.** Lost on the gate (option 3 of "where").

### Who wins when two want the device

1. **First wins for automatic starts; a deliberate launch may replace; the replaced owner queues (chosen).** udev-started
   owners never replace anything. A rig deployment, or `robot-drivers launch --replace`, takes the name over with
   like_keras' replace hand-off (Zach's "latest thing running takes precedence"). The owner it replaced does not exit: it
   waits in line for the name (the D-Bus owner queue) and takes it back when the rig stops, so RobotDx keeps working.
2. **Latest always wins, including udev.** Lost: a `Restart=` unit and a rig deployment would replace each other forever;
   D-Bus refuses to store "replace" for that reason.
3. **First always wins, replacement never.** Lost: contradicts Zach's call; changing the code under a running device
   would need a manual stop first.

## Decision

### The trigger path

```mermaid
flowchart LR
  P["plug in"] --> U["udev: rule generated from robot-driver.toml matches"]
  U --> S["systemd --user starts lk-owner@usb:0483:5740:272813EF"]
  S --> O["robot-drivers owner: plan() → take the name → builder(device) → start → serve"]
  O --> N["$XDG_RUNTIME_DIR/like_keras/usb:0483:5740:272813EF.sock"]
  N --> R["RobotDx attaches (read-only)"]
  N --> C["scripts, teleop: lk.attach"]
  X["unplug"] --> B["device unit gone → BindsTo stops the owner → leases drop, port closes, name released"]
```

1. **Device appears.** The kernel's event reaches udev. A rule generated from the registry matches it on one subsystem
   (`tty` for a USB serial adapter, `usb` otherwise) so one plug is one event, on vid:pid **and** the strings
   (`ATTRS{product}=="fdcanusb"`), and adds `TAG+="systemd"`, `ENV{SYSTEMD_USER_WANTS}+="lk-owner@<name>.service"`.
2. **Match.** `<name>` is the device's stable name (below). The unit runs `robot-drivers owner <name>`, which reads the
   registry and finds exactly one strong claim.
3. **Start or attach.** `plan()` decides from read-only facts (does the name answer, who holds its lock, who holds the
   port without the lock). Start: take the name's lock, then call the driver's builder, then start the deployment, then
   serve it under the name and tell systemd it is ready. A builder may scan the bus, because the lock is already held.
4. **Hand-off.** A deliberate launch with replace asks the current owner to let go. The old owner drops every write
   lease (so a commanding client sees a refusal, not silence), closes the port and gives up the name; the new owner takes
   it. The old one waits in line. Clients reconnect to the same name and take their leases again; leases never transfer.
   During the gap the boards fall back to their own timeout stop (moteus `timeout_mode`).
5. **Device leaves.** The unit is bound to the device (`BindsTo=`), so systemd stops the owner; it drops leases, closes
   the port, removes its name. RobotDx shows the silent port (`NoPortValue`, existing).

### The device's name (one change to today's convention)

The name is the device key **without the port** when the device has a serial: `usb:0483:5740:272813EF`. Only a device
with no serial keeps the port (`usb:0483:5740@1-3`). WHY: the same adapter moved to another USB port must keep its
address, or every attached script loses it; with the port in the name it would become a new device. A bonus: `:` is
valid in a systemd unit instance and `@` is not, so the name is the unit instance with no escaping. This changes PEP
0013's socket convention (`usb:0483:5740:272813EF@1-3.sock`) and `driver_moteus.owner.device_key` (unlanded): the
Developer view matches a socket to a device by this name; the port stays a fact on the row.

### The API

What a driver adds (in its own `robot-driver.toml`, the registry lane's schema plus one field):

```toml
[[driver.match]]
key = "usb:0483:5740"
product = "fdcanusb"
owner = "driver_moteus.owner:adapter_deployment"   # (device: robot_msgs Usb) -> lk.Deployment, not started
```

What the launcher offers (`robot_drivers.launcher`; each function is also a CLI verb):

```python
address = launcher.launch(device)          # attach-or-start, idempotent; returns "unix:.../usb:0483:5740:272813EF.sock"
arm = lk.attach(address)                   # every client, always: attach only
launcher.owners()                          # read-only: name, driver, pid, started by (plug-in | rig | by hand), state
launcher.plan(name, claims, seen, replace=False)   # pure: attach | start | refuse, and why
launcher.udev_rules(declarations)          # pure: registry -> rules text (plus the one unit template)
```

| Verb | Does | Stock underneath |
|---|---|---|
| `robot-drivers launch <device> [--replace]` | attach-or-start; prints the address | `systemctl --user start lk-owner@<name>` (returns when the owner says ready) |
| `robot-drivers owners [--json]` | every claimed device → its owner or why none | `systemctl --user list-units 'lk-owner@*'`, the lock, the socket |
| `robot-drivers owner <device>` | run one owner in the foreground (the unit's command; also by hand) | — |
| `robot-drivers install-rules` | write the udev rules and the unit template from the registry | `udevadm control --reload` |
| stop | stock, no verb of ours | `systemctl --user stop lk-owner@<name>` |

What like_keras adds (the plug-in chat's lane "lock + replace handshake"): **name ownership** for any deployment, device
or not. Holding a name = an `flock` on `<name>.lock` for the process's life plus serving `<name>.sock`; a replace
request; a "replaced" exit the unit counts as clean; a waiting place in line. Spelling is that lane's call; the
launcher needs only "take this name (replace or not), then serve this deployment under it". This also retires the
symlink in `driver_moteus.owner.serve` (a system name could not hold `:`), and like_keras' "connect, then delete the
dead socket" step, which races when two starters both see a dead socket.

A sketch of `plan()` proves the decision reads as a table (this code plus seven example calls, run 2026-12-11 on python 3.12; the output is below):

```python
from dataclasses import dataclass


@dataclass(frozen=True)
class Claim:            # robot_drivers registry: which driver's [[driver.match]] fits this device
    driver: str
    owner: str          # the driver's builder, "module:function" -> a like_keras Deployment
    strong: bool        # vid:pid + a product/manufacturer string (or serial)


@dataclass(frozen=True)
class Seen:             # read-only facts about who has the device now (/proc, the name's lock, the socket)
    socket_answers: bool = False
    lock_holder: str | None = None        # "pid 812 lk-owner@...", "pid 4410 fivebar deployment"
    tty_holders: tuple[str, ...] = ()     # openers that hold the port WITHOUT the lock (moteus_tool, old code)


@dataclass(frozen=True)
class Plan:
    action: str         # "attach" | "start" | "refuse"
    why: str


def plan(name: str, claims: list[Claim], seen: Seen, *, replace: bool = False) -> Plan:
    if not claims:
        return Plan("refuse", "no driver claims it (unclaimed device)")
    if len(claims) > 1:
        return Plan("refuse", f"claimed by {len(claims)} drivers: {[c.driver for c in claims]}")
    if not claims[0].strong:
        return Plan("refuse", "vid:pid-only claim: would open someone else's device")
    if seen.tty_holders and not seen.lock_holder:
        return Plan("refuse", f"held without the lock by {seen.tty_holders[0]}: no owner can open it safely")
    if seen.socket_answers and not replace:
        return Plan("attach", f"{name} already has an owner ({seen.lock_holder})")
    if seen.lock_holder and replace:
        return Plan("start", f"replace {seen.lock_holder}: it releases, then the new owner takes the name")
    if seen.lock_holder:
        return Plan("attach", f"{seen.lock_holder} is starting; wait for {name} to answer")
    return Plan("start", f"start {claims[0].owner} as {name}")
```

```text
first plug-in                -> start   start driver_moteus.owner:adapter_deployment as usb:0483:5740:272813EF
second plug-in event (race)  -> attach  pid 812 lk-owner@ is starting; wait for usb:0483:5740:272813EF to answer
already owned                -> attach  usb:0483:5740:272813EF already has an owner (pid 812 lk-owner@)
rig owns it                  -> attach  usb:0483:5740:272813EF already has an owner (pid 4410 fivebar deployment)
rig takes over               -> start   replace pid 812 lk-owner@: it releases, then the new owner takes the name
stray moteus_tool            -> refuse  held without the lock by pid 3212 python3: no owner can open it safely
generic ST serial port       -> refuse  vid:pid-only claim: would open someone else's device
```

### The seams

- **io-monitor (RobotDx): a read-only observer.** It shows what `owners()` shows (it may run `robot-drivers owners
  --json` or read the same things itself: unit state, the lock holder from `/proc/locks`, whether the name answers) and
  attaches to the name. ~~It never calls `launch`~~ (superseded 2026-12-11 by
  [PEP 0007](0007-robotdx-may-call-robot-drivers-launch-on-a.md): it may run `robot-drivers launch` on a person's
  confirmed press), never opens a device, never starts a unit itself. Its rows: "owned by
  lk-owner (plug-in)", "owned by fivebar deployment pid N", "claimed, no owner", "owner failed: <last journal line>",
  "held without the lock by pid N". Its registry reading (PEP 0013's probe) moves to the TOML registry when registry-v2
  lands, so RobotDx and the launcher read one source.
- **like_keras: the Deployment is the unit of ownership.** The launcher hands like_keras a built `Deployment` and a name;
  like_keras owns the lock, the socket, the leases and the hand-off. A rig's own deployment takes its devices' names the
  same way (and owns its buses in-process, as the prior-art sweep recommends for the 1 kHz loop), so a client cannot
  tell a plug-in owner from a rig owner.
- **The owner process: what the launcher runs.** The plug-in chat's "owner process" is `robot-drivers owner <name>` plus
  the driver's builder. `driver_moteus.owner.serve`'s generic half (refuse if the name answers, link the socket, signals)
  moves into the runner and like_keras; driver_moteus keeps `adapter_deployment`, taking the matched device instead of a
  bare serial.
- **The driver: one declaration, one function.** No launcher code per driver. The registry gate (`robot-drivers check`)
  adds one rule: an `owner =` target must exist and return an unstarted `Deployment` (checked against the twin, never
  real hardware).

### Failure cases

| Case | What happens | Mechanism |
|---|---|---|
| Two plug-ins race (two uevents, or udev and a manual `launch` at once) | One owner. Same unit name → systemd starts it once; any second starter finds the name's lock held, waits for the name to answer and attaches. | systemd instance names + `flock` (kernel-released on death) |
| Owner crashes | Lock and port are released by the kernel; systemd restarts it with backoff and gives up after its start limit; clients reconnect to the same name and retake leases; the boards fall to their own timeout stop meanwhile; RobotDx shows "owner failed" with the journal line. | `Restart=on-failure`, `StartLimitBurst=`, board watchdog |
| Owner refuses (port held without the lock, weak or double claim) | It exits with "refused" and is not restarted; the reason shows in `owners` and RobotDx. | `RestartPreventExitStatus=` |
| Device re-enumerates on another port | Same serial → same name → same unit and socket; the old instance stops on remove, the new one starts on add; the port is just a fact. No serial → it is a new device. | the name has no port |
| A rig deployment already holds the device | The plug-in owner finds the name owned and exits quietly as "already owned"; RobotDx attaches to the rig's name. If the rig deployment starts after the plug-in owner, it replaces it; the plug-in owner waits in line and takes the name back when the rig stops. | like_keras name ownership + replace + queue |
| A tool or old code holds the port without taking the lock (`moteus_tool`, `arm_hold`) | The owner refuses rather than steal bytes; RobotDx shows "held without the lock by pid N". Exclusive open on the tty is added as a guard for non-root openers. | `/proc` holders (driver_moteus owner already checks), `TIOCEXCL` *(not re-checked)* |
| Owner started by a plug-in | Reads only; never commands on launch; writes only arrive through leases. | like_keras leases |
| Driver not installed on this machine | No rule is generated for it; a manual `launch` says "driver_x not installed". | `install-rules` reads installed drivers only |
| Headless machine (the arm mini PC) | User units only run with a user manager: needs lingering enabled once. | `loginctl enable-linger` *(not re-checked)* |
| A device with no plug event (Ethernet camera, a remote box) | Out of v1: no udev event, so it is `launch <key>` by hand or a rig deployment. The same name and owner runner apply. | — |

### Off-the-shelf map

| Element | Stock part | Our call |
|---|---|---|
| Seeing a plug | kernel uevent + udev | adopt; build no watcher |
| Which driver | Linux modalias / `MODULE_DEVICE_TABLE` (ids as data); Home Assistant `usb:` matchers; mjbots' own fdcanusb udev rule (product string) | the registry's `[[driver.match]]` (registry-v2) |
| Loading the driver for a match | modalias autoload (`modprobe` on uevent) | `install-rules` generates the rules from the registry, as `depmod` generates `modules.alias` |
| Starting the owner | udev `TAG+="systemd"` + `SYSTEMD_USER_WANTS` → template unit | adopt literally (`lk-owner@.service`) |
| Stop on unplug | `BindsTo=` the device unit | adopt |
| Restart, start limits, logs | systemd `Restart=`, `StartLimit*`, journal | adopt; RobotDx reads them |
| Ready / "launch returns when up" | `Type=notify` + `sd_notify READY=1` | adopt: `launch` = `systemctl --user start` |
| One owner per name | D-Bus `RequestName`; `flock` | like_keras name lock |
| Hand-off, latest wins | D-Bus `REPLACE_EXISTING` + owner queue; X11 `--replace`; logind `TakeControl` | like_keras replace + queue |
| Attach-or-start | D-Bus service activation; `systemctl start` is idempotent | `launch` |
| Clients | gpsd clients; ros2_control's state broadcaster (reads, takes no commands) | `lk.attach`, RobotDx attach-only |
| What a driver provides | Kubernetes device plugins (a plugin advertises devices and prepares them; kubelet runs the workload) | the builder: the driver prepares, the launcher runs |
| Owner lifecycle | ROS 2 lifecycle nodes (configure / activate / deactivate) | like_keras activate / deactivate already; no second lifecycle |
| Late-joining processes | dora dynamic nodes (started outside the dataflow, join by id) | `lk.attach` by name is the same idea |
| Zero-gap restart of the same owner | systemd `.socket` units + the fd store | later, not v1 |

## Consequences

- **Easy:** a new driver gets plug-and-show by adding `owner =` to its match and writing one builder; RobotDx needs
  nothing per driver; scripts write `lk.attach(launcher.launch(device))` and never care who started it; the rig and the
  loose plug-in owner are the same address.
- **Hard / accepted:** user systemd units need a user manager (lingering on headless boxes); installing the udev rules
  writes `/etc/udev/rules.d` once per machine (root); like_keras gains a name lock and a hand-off it does not have yet;
  the name convention changes for devices with a serial (PEP 0013 and `driver_moteus.owner.device_key` follow).
- **Not decided here:** reading `can0` through the kernel instead of through the owner (prior-art improvement 4; needs
  the owner on SocketCAN and a rig test); a RobotDx "start owner" button (Zach: RobotDx "just needs to basically like
  attach", so none).
- **Defaults taken at acceptance (2026-12-11, on Zach's standing rule "it just goes with its default particularly on these
  things that are easy to reverse"; change any of them by editing this record):**
  1. When a rig deployment stops, the queued plug-in owner takes the device back, so RobotDx keeps showing it.
  2. Every owner can be replaced by a deliberate launch; a deployed cell cannot (yet) refuse replacement. Add a
     `replaceable = false` flag (as D-Bus does) when a cell needs it.
  3. An owner started by a plug-in never sends commands on its own; clients command through it only via the existing
     write leases.
- **Build order:**
  1. registry-v2 lands (the TOML matches).
  2. like_keras name ownership: lock, replace, queue, "replaced" exit (plug-in chat).
  3. `robot_drivers.launcher`: `plan()` with this table as its acceptance test, the owner runner, `launch`, `owners`,
     `install-rules` (plug-in chat).
  4. driver_moteus: `owner =` in its `robot-driver.toml`; `adapter_deployment(device)`; drop its own `serve`.
  5. io-monitor: the owner column from `owners`, the socket name without the port.
  6. The plug-in test: a fake device appears (recorded sysfs, the registry's plug-in replay) → the twin owner starts →
     RobotDx's rows fill → unplug → the row goes silent.
- **Evidence so far:** the `plan()` sketch above, run verbatim; the prior-art note; the code read: driver_moteus
  `claude/layout` `80bcbd6` (`owner.py`), robot_drivers `registry-v2` `1d694b9` (`tests/test_device_registry.py`),
  io-monitor `ae11c42` (`io_facts/registry.py`, `plugins/component_subscriber.py`), like_keras `7f7c62a` (`attach.py`).

## Amendments

### 2026-12-11 · `part =` is the default; `owner =` only for a device with children

Zach, on the first draft's one-builder-per-driver rule:

> "why would we need a separate owner for these different things? That feels a bit verbose... Shouldn't like Keras just
> have one thing it can support all components with?"

- A `usb:` `[[driver.match]]` (a device that plugs in) declares **exactly one** of `part = "module:callable"` (`callable(device: DeviceAddress)` returns
  the driver; a class or a `from_device` classmethod is fine) or `owner = "module:function"` (returns an unstarted
  `lk.Deployment`). `owner` is for a device with children (today the fdcanusb: adapter -> boards). Any other match (a
  pi3hat bus, a CPU, a disk) may declare one and is checked the same way, but needs none: no plug event starts it.
- With `part`, the runner's default owner is one `robot_drivers.component(part, contract=CONTRACTS[part_type])` alone in
  a Deployment, every port exposed (`launcher.part_deployment`). `part_type` is the match's optional field, else the
  driver's only `part_types` entry. WHY the type is given and never read from the part: `component()` would call
  `part.settings()`, and a camera's opens its SDK while the owner is only being built
  (`tests/test_launcher.py::test_building_the_default_owner_calls_nothing_on_the_part`, a spy whose every call raises).
- `robot-drivers check` is red when a match declares neither or both, a target is not `module:callable`, a target does
  not import and resolve to a callable in the driver's env (behind the no-device sandbox, nothing called), or a `part`
  has no resolvable type or a type that is not a CONTRACTS key. Each has a mutation test. **Consequence:** a driver repo
  with a `usb:` match goes red until it declares one (driver_realsense and driver_obsbot on 2026-12-11, whose sessions
  were told).

### 2026-12-11 · What the build changed, and why (each reversible)

1. **The device binding is a second, tiny template, `lk-plug@.service`,** not `BindsTo=` on the owner. udev wants
   `lk-plug@<name>`; it is `BindsTo=dev-lk-%i.device` (the alias the rule gives the device), `Wants=lk-owner@%i` and
   `PropagatesStopTo=lk-owner@%i`, so unplugging stops the owner (`systemd.unit(5)`: a stop request propagates). WHY: a
   `BindsTo=` on the owner makes `systemctl start lk-owner@X` wait ~90 s and fail for any device with no device unit:
   a device whose rules are not installed yet, an Ethernet device, the fake driver. The owner template has no device
   dependency, so `launch` works the same for all of them.
2. **The rule matches the USB device itself** (`SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device"`, one event per plug) on
   vid:pid **and** a case-insensitive glob of each string, not the `tty` child. One rule shape for serial adapters and
   cameras; the owner's `Restart=on-failure` covers a tty node that appears a moment later. **Only a device with a serial
   starts on plug-in** (`ATTR{serial}=="?*"`): a no-serial name (`usb:...@1-3`) needs `\x40`/`\x2d` escaping inside
   the udev string; it is `robot-drivers launch` by hand for now.
3. **like_keras' part is CONTRACT §15 A77** (A76 went to another amendment the same hour): `like_keras.names`
   (`Name.take`, `holder`, `serve_as`, `own`). Holding a name = `flock` on `<name>.lock` + serving `<name>.sock`;
   `CONTROL {"replace": true}` on the socket; the replaced owner drops every write lease (writers read `REFUSED
   "replaced by ..."`), stops, releases and waits in line; `EXIT_REPLACED = 10` only with `queue=False`. **A plain
   `Deployment.start()` takes its system's name with the same lock but refuses replacement** (D-Bus's default), because
   nothing could rebuild it afterwards; a rig deployment that should hand over starts through `names.own`.
4. **`launch --replace`**: when the name's holder is our own `lk-owner@` unit, it is `systemctl --user restart` (the
   stock same-owner hand-off); otherwise it leaves a one-shot `<name>.replace` file beside the socket that the unit's
   next start reads and deletes. `robot-drivers owner <device> --replace` is the by-hand / rig form.
5. **The runner execs the driver's interpreter** (`<driver>/.venv/bin/python`, else robot_drivers' own) on
   `python -m robot_drivers.launcher serve ...`, keeping the pid systemd watches (`Type=notify`, `NotifyAccess=main`).
   It puts the editable source trees of robot_drivers, like_keras and robot_components (and the driver's `src/`) first
   on `PYTHONPATH`. WHY: the runner, the name lock and the default wrapper are one version per machine; a driver's env
   pins older copies that predate them (driver_moteus pins robot_drivers and like_keras by git).
6. **Exit codes:** 0 = stopped, or "already owned" (another process holds the name; RobotDx attaches to it), 10 =
   replaced without a queue (`SuccessExitStatus=10`), 11 = refused (`RestartPreventExitStatus=10 11`: failed, never
   restarted, reason in the journal and in `owners`).
7. **Not built:** `TIOCEXCL` on the tty (the driver opens the port, not the launcher); the "port held without the lock"
   check reads `/proc/*/fd` of this user's processes only.
8. **Checked on this box, not from memory** (systemd 255, `man systemd.unit / systemd.service / systemd.device`,
   2026-12-11): `SYSTEMD_USER_WANTS=` needs `TAG+="systemd"` and acts only when the device first becomes active;
   `SYSTEMD_ALIAS=` names the device unit from an absolute path; `BindsTo=` stops on unplug; `PropagatesStopTo=` (249+);
   `SuccessExitStatus=` / `RestartPreventExitStatus=`; `NotifyAccess=main` for `Type=notify`; `StartLimitBurst=` lives
   in `[Unit]`. `systemd-analyze --user verify` and `udevadm verify` pass on the generated files (tests). Lingering is
   already on for `bam` (`loginctl show-user bam -p Linger`).
9. **Not verified yet:** a real plug-in. Installing the rules writes `/etc/udev/rules.d` (root): `robot-drivers
   install-rules` prints the one `sudo install ... && sudo udevadm control --reload` line for Zach, then a replug (or
   `robot-drivers launch`) starts the owner. The rig was off on 2026-12-11.

### 2026-12-11 · The launcher runs deployed drivers, never dev checkouts (`robot-drivers deploy`)

Found live by the CANFD session: `robot-drivers launch usb:1209:2323:272813EF` refused with "driver_moteus declares no
part = or owner =", because the registry read `/home/bam/driver_moteus`'s working tree, which a peer had on another
branch. A dev checkout is not a safe thing to launch from: peers switch branches, and the runner executes what it reads.

- `robot-drivers deploy [<repo>...] [--sha <sha>]`: per driver, `git fetch`, then `robot-drivers check` on origin/main
  (or `--sha`) in a detached candidate worktree; green -> `~/.local/share/robot-drivers/drivers/<name>` (a detached
  worktree of that repo at that sha, its own `.venv` from `uv sync --frozen`) and `deployed.json` records name -> sha;
  red -> the previous deployment stays, and why is printed. That is the update gate. Rollback = `deploy <repo> --sha
  <old>`. **Update a driver = land on main -> `robot-drivers deploy`** (how-to "Add a new device, update a driver").
- `launch`, `owner`, `owners`, `install-rules` and the units read only the deployment (`launcher.declarations()`);
  nothing deployed -> they refuse and say "run robot-drivers deploy". `match` reads it too, and falls back to `~` with a
  note when nothing is deployed. `--roots` (or `$ROBOT_DRIVERS_ROOTS`) is the explicit development opt-in.
- `owners --json` carries each driver's deployed sha and `update_available` (origin/main, as last fetched, is not the
  pin); `deploy --list` prints the same.
- `launch --dry-run` says attach / start / refuse and why, and starts nothing.
- Still from a checkout: robot_drivers itself (the unit's `ExecStart` is `~/robot_drivers/.venv`) and the like_keras /
  robot_components source trees it puts first on the owner's `PYTHONPATH`. Pinning those is the next step if they bite.

### 2026-12-11 · No-serial devices start too; every claimed device's nodes are plugdev 0660

Supersedes item 2's "only a device with a serial starts on plug-in". The OBSBOT Tiny 4K has no USB serial
(`usb:3564:fef4@<port>`) and is one of the three target devices.

- **A second start rule per match, `ATTR{serial}==""`**, with the instance `usb:<vid>:<pid>:port<busnum>_<devpath>`
  (from `$attr{busnum}` / `$attr{devpath}`); `launcher.name_of_instance` reads it back as the device name
  `usb:<vid>:<pid>@<bus>-<devpath>` (the socket and lock name), and `unit_instance` writes it, so a plug and a `launch`
  start the same unit. WHY not `port-$kernel` (the coordinator's first spelling): systemd turns `-` into `/` in `%I`, and
  the `/dev/lk/<instance>` alias's device unit escapes `-` as `\x2d`, so `lk-plug@`'s `BindsTo=dev-lk-%i.device` would
  name a unit that never appears (`tests/test_udev_rules.py` checks both with `systemd-escape`). Serial devices are
  unchanged.
- **Node permissions in the same file**: for every claimed USB device, `GROUP="plugdev", MODE="0660"` on the USB device
  node, its ttys and its video4linux nodes (ATTRS on the parent's vid:pid and strings), and `ID_MM_DEVICE_IGNORE` on its
  ttys so ModemManager never probes them. WHY plugdev, not `uaccess`: a headless user service has no seat (`bam` is in
  plugdev, not dialout); WHY here: the fdcanusb's tty is 0666 today only through a separately installed
  `70-fdcanusb.rules`.
- **The sudo line gains a trigger** so already-plugged devices get the permissions now:
  `sudo install -m 0644 ~/.config/robot_drivers/90-lk-owner.rules /etc/udev/rules.d/90-lk-owner.rules && sudo udevadm
  control --reload && sudo udevadm trigger --subsystem-match=usb --subsystem-match=tty --subsystem-match=video4linux
  --action=add`. An owner still starts only on a device's first activation (`systemd.device(5)`), so a device plugged
  before the rules needs a replug or `robot-drivers launch`.


### 2026-12-11 · One runner stack: owners run on robot_drivers' interpreter, and the gate imports what will run

**What broke.** With Zach's real devices plugged in, `robot-drivers launch` for the D405 and the EMEET PIXY looped in
`lk-owner@` on ImportErrors (`SteppedSwitch` from robot_models, `SwitchCommand` from robot_msgs.control). The runner exec'd
the *driver's* interpreter and prepended only robot_drivers / like_keras / robot_components source trees, so a new
robot_drivers ran against the driver lock's old robot_msgs / robot_models. Moteus worked only because its pins happened to
be new enough. The gate never saw it: `check` imported targets in the driver's env alone, which is not what runs.

**Options.** (a) Prepend every first-party source tree too — works only while the launcher env is editable, breaks the
day it is a pinned install. (b) Each deploy installs robot_drivers at a pinned rev into the driver env, deps resolved
together — right in principle, but every driver lock then has to move with every robot_drivers release.
**(c, chosen)** The owner runs on robot_drivers' own interpreter: the runner stack (robot_drivers, like_keras,
robot_components, robot_msgs, robot_models, robot_diagnostics, robot_state_machine) is the one version robot_drivers'
tests ran. The driver contributes its code (`src/`, front of `sys.path`) and its venv's site-packages (its vendor SDKs,
*behind* the stack, `.pth` files read): `launcher.compose()`; `serve --driver-repo`. A driver env on another Python
minor is refused (its compiled SDKs would not load).

**Gate.** `launcher.probe_runner` imports exactly that composition behind the no-device sandbox: the runner imports, the
default wrapper for a `part =`, and each target. `robot-drivers deploy` runs it after the sync and puts the previous pin
back on red (nothing deployed if there was none); `robot-drivers deploy --verify` checks every deployed driver without
moving pins. Tests: `tests/test_runner_stack.py` (a shadowed old `robot_diagnostics` in the driver env must lose —
mutation-tested: prepending the driver site turns it red), `tests/test_deploy.py` (red keeps the pin).

**Consequence.** A driver that needs a newer robot_msgs than the runner stack has is red until robot_drivers moves; a
driver may no longer rely on an *older* message package than robot_drivers ships. Undo: `git revert` this commit.

### 2026-12-11 · the default owner wraps with robot_components.component

Zach: "robot component almost has like the registry of robot components that you can add to the system ... everything
else is just really kind of like pure functional standard library. And then we only add the asynchronous stuff ...
right at the end". `part_deployment` now builds the one-component Deployment from `robot_components.component(part,
contract=CONTRACTS[part_type])` (lazy import, as like_keras is), not `robot_drivers.component`; the runner probe's
`PART_IMPORTS` checks `robot_components` accordingly. Same component class for every part type (robot_components'
`tests/test_registry.py`). Undo: `git revert` this commit.

### 2026-12-11 · Superseded: start / stop / status are like_keras CLI verbs (`lk run / start / stop / status`); no transfer, no auto-start

Zach, the same day, after living with it: *"the happy path is just in dev no system running I just plug it in and I want
to see whats going on, then you can kill it or once deployed then you just attach to what is running. This transfer of
ownership feels very fragile... So like in v1 we don't have any transfer of ownership. I almost just imagine like you
have a button in robotdx to start/stop component... like robot dx is a debugging thing it shouldn't take precedence
really"*; then *"I feel these should actually just be like Keras CLI commands ... This kind of mirrors ROS... let's
please migrate this over to like Keras CLI"*; and *"this is something that like Keras is going to deal with completely.
We don't really have to think about it. To launch it, all we'll have to do is do like the like Keras CLI command to just
like start, stop, run, or whatever. And then we can just like attach to it"*.

**What changed.** The lifecycle moved to like_keras (CONTRACT §15 A79): `lk run / start / stop / status` start a
deployment by name as a stock systemd transient user unit, refuse a running name, and stop whoever holds it. A77's
replace, owner queue and `EXIT_REPLACED` are gone (this launcher was their only user). robot_drivers keeps only what
is about devices and drivers:

- `robot_drivers.launcher:target`, registered on like_keras' entry point group `like_keras.targets`: a device key, port
  path or /dev node -> the ONE deployed driver that strongly claims it -> a like_keras Target (the name; `build()`
  composes the runner stack and calls `owner =` or wraps `part =`; the processes holding its nodes without the name;
  robot_drivers' interpreter). Device resolution, `claims_for` / `declarations`, `compose` / `probe_runner` /
  `verify_deployment` and `robot-drivers deploy` are unchanged.
- `robot-drivers install-rules`: udev rules for node **permissions only** (plugdev 0660 on usb / tty / video4linux, a
  tty kept from ModemManager), staged and `udevadm verify`-ed, plus the sudo line. Nothing starts on plug-in.
- Deleted: `plan()` and its replace logic, `robot-drivers launch / owners / owner`, `--replace` / queue / the marker file,
  the `lk-owner@` / `lk-plug@` templates and `unit_files`, the SYSTEMD_USER_WANTS / TAG+="systemd" / /dev/lk alias
  rules, `tools/launcher_lifecycle.py`. The toml key `owner =` stays for compatibility (follow-up: rename it to
  `deployment =`; no driver is migrated this round).

**Live migration (2026-12-11).** The four running `lk-owner@` units (fdcanusb 272813EF, D405, EMEET PIXY, OBSBOT) were
stopped and started again with `lk start <device>`; then `~/.config/systemd/user/lk-plug@.service` and
`lk-owner@.service` were removed and the user manager reloaded, so the installed udev rule's wanted unit no longer
exists and plug-in starts nothing, without sudo. Installing the new permissions-only file is Zach's one sudo line
(`robot-drivers install-rules` prints it).

**Undo.** `git revert` this commit (and like_keras' A79 commit); `robot-drivers install-rules` on the reverted tree
writes the templates again.
