# Add a new device, update a driver

A driver claims its devices in its own repo's `robot-driver.toml`, as static data (the way a udev rule or Home
Assistant's `manifest.json` does): RobotDx and `robot-drivers match` read the file without importing the driver.
`robot-drivers check` is the gate every driver passes before it lands ([PEP 0005](../peps/0005-a-driver-registers-its-devices-as-static-driver.md)).

```mermaid
flowchart LR
  plug["plug the device in"] --> add["robot-drivers add &lt;repo&gt; --from-device 1-3<br/>(reads sysfs only)"]
  add --> toml["robot-driver.toml<br/>[[driver.match]] key + product"]
  add --> rec["tests/data/plugged/&lt;device&gt;/<br/>its sysfs attribute files"]
  toml --> check{"robot-drivers check &lt;repo&gt;<br/>the gate"}
  rec --> check
  check -- red --> fix["fix the declaration"] --> check
  check -- green --> land["land on main"] --> live["RobotDx + robot-drivers match<br/>read it live"]
```

## Add a new device

1. Write the driver (its repo, its rulers) and its `[[driver]]` entry in `robot-driver.toml`
   ([adopt the ladder](adopt-the-ladder.md)).
2. Plug the device in and find its USB port path (`1-3`), its `/dev` node or its network interface:

    ```bash
    uv run --project /home/bam/robot_drivers robot-drivers match
    ```

3. Write its match and record it for the replay. This reads `/sys` only; it never opens the device:

    ```bash
    uv run --project /home/bam/robot_drivers robot-drivers add /home/bam/driver_moteus --from-device 1-3
    ```

    A real run (on a scratch copy of driver_moteus, 2026-12-11):

    ```text
    --- a/robot-driver.toml
    +++ b/robot-driver.toml
    @@ -1,9 +1,14 @@
    -schema = "robot-driver/1"
    +schema = "robot-driver/2"

     [[driver]]
     name = "driver_moteus"
     part_types = ["servo"]
     rulers = "tests/test_driver_rulers.py::TestMoteusDriverRulers"
     backend = "twin"
    +
    +[[driver.match]]
    +key = "usb:1209:2323"
    +manufacturer = "mjbots"
    +product = "fdcanusb"

    recorded 11 sysfs attribute files in .../driver_moteus/tests/data/plugged/fdcanusb-1-3 (the D-plug replay)
    driver_moteus now claims usb:1209:2323:272813EF@1-3 (mjbots fdcanusb) by usb:1209:2323 with its manufacturer + product strings
    ```

    Writing the block by hand is the same thing: `key` is a robot_msgs `address_key` pattern (`usb:<vid>:<pid|*>`,
    `can:<bus>`, `eth:[host][:port]`, `net:<ifname>`, `host:{hostname}`, `pci:`, ...); a USB match also needs the
    `manufacturer` and/or `product` string the device carries (substring, case-insensitive), because a bare vid:pid
    claims other vendors' devices (0483:5740 is ST's Virtual COM Port, 1209:2323 is candleLight).
4. Run the gate:

    ```bash
    uv run --project /home/bam/robot_drivers robot-drivers check /home/bam/driver_moteus
    ```

    ```text
    PASS driver_moteus  /home/bam/driver_moteus  (robot-driver/2 · 7 matches · discovery agrees · plugged 2/2 strong, strangers refused)

    1/1 driver repos pass the gate
    ```

5. Land the repo. Nothing else registers it: the registry is read live from every `~/*/robot-driver.toml`.

## Update a driver

**Update a driver = land it on its main, then `robot-drivers deploy`.** The launcher (which starts a device's owner when
it is plugged in, [PEP 0006](../peps/0006-the-component-launcher-is-robot-drivers-registry-driving.md)) never runs a dev
checkout: it runs each driver's deployed commit, `~/.local/share/robot-drivers/drivers/<name>`, a detached worktree with
its own `.venv`. `deploy` checks the driver's `origin/main` in a candidate worktree; green moves the pin, red keeps the
previous one and prints why. Whatever branch a peer has the dev checkout on does not matter.

```bash
uv run --project /home/bam/robot_drivers robot-drivers deploy /home/bam/driver_moteus
```

```bash
uv run --project /home/bam/robot_drivers robot-drivers deploy --list
```

Roll back by pinning an older commit through the same gate:
`uv run --project /home/bam/robot_drivers robot-drivers deploy /home/bam/driver_moteus --sha <older sha>`.
Start it, look at it, stop it: `lk start <device>`, `lk status <device>`, `lk stop <device>` (like_keras, run from
`/home/bam/robot_drivers/.venv/bin/lk`). Running a dev checkout on purpose: `ROBOT_DRIVERS_ROOTS=/home/bam lk start
<device>` (development only).

A `usb:` match must say what `lk start` runs: exactly one of `part = "pkg.mod:Callable"` (the driver; the default deployment
wraps it, typed by `part_type` or the driver's only part type) or `owner = "pkg.mod:function"` (a whole like_keras
Deployment, for a device with children such as the fdcanusb).

Before landing, edit the driver repo (its code, its `robot-driver.toml`, or both), run the gate on it, and land:

```bash
uv run --project /home/bam/robot_drivers robot-drivers check /home/bam/driver_moteus
```

Every driver at once (no repo = every registered one; RobotDx's release gate runs this before a Stable promote):

```bash
uv run --project /home/bam/robot_drivers robot-drivers check
```

## What the gate checks

| Red when | Why |
|---|---|
| `robot-driver.toml` is missing, empty, not TOML, or has an unknown schema / field / key | an empty or misspelt declaration must never pass as "claims nothing" |
| a `usb:` match has no `manufacturer` or `product` string | a generic vid:pid claims a stranger's device |
| the driver's `discovery.MATCHES` / `MATCH_STRINGS` (read in its own env, no-device sandbox) disagree with the TOML | one fact, two places: they must say the same |
| a recorded device in `tests/data/plugged/` is not claimed, claimed weakly, or claimed by another driver too | rung D-plug: it must claim exactly its own device, strongly |
| the same ids with another vendor's strings are claimed | the strings must actually narrow the match |
| a driver with USB matches has no recorded device | the claim was never tried on the real thing |
| a `usb:` match declares neither or both of `part =` / `owner =`, a target that does not import and resolve to a callable in the driver's env, or a `part` with no single CONTRACTS type | the launcher must know exactly what to run, and building it must not touch the device |

Each red case is a test in `tests/test_device_registry.py`.
