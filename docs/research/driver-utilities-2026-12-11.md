# Driver utilities: the standard set (research, 2026-12-11)

Read-only research for Zach's ask: "a good list of the utilities that we want each driver to support … maybe it's generally a bus driver … identify the CAN IDs on it … a startup utility you can optionally run automatically … launch the stock viewer (tview, realsense-viewer)."

**Verdict.** Keep the four side-effect classes (`query | interrupts | changes | moves` — core.py has `changes` too, the brief said three). Every driver keeps `check_comms`, `reset`, `identify`, and gains `startup` plus `open_console` when a vendor tool exists. Most extras already have frozen names in RobotDx's vocabulary (io-monitor `docs/actions-vocabulary-v0.1.md`); robot_drivers should adopt those names, not invent a second set. Bus and device stay separate types (they already are).

## 1. Proposed table

Danger is per driver (RobotDx rule): the class shown is the usual one.

### (a) Common — every driver

| name | title | side effect | summary | vendor evidence |
|---|---|---|---|---|
| `check_comms` | Check communication | query | ask once, report who answered and how fast | moteus id scan, `rs-enumerate-devices`, Dynamixel ping, Shelly status |
| `identify` | Identify (wiggle / snapshot / flash / jog / address) | query…moves | show which physical thing this row is, harmlessly | Dynamixel LED, moteus wiggle (ours), realsense snapshot |
| `reset` | Reset… | interrupts | restart the device; live settings back to stored | moteus `d reset`, ODrive `reboot()`, Dynamixel Reboot, RealSense `hardware_reset()`, CANopen NMT reset node |
| `startup` | Start up | highest of its steps (≤ changes) | bring-up sequence; idempotent; see (c) | ros2_control `on_configure` |
| `open_console` | Open console (tview) | interrupts | launch the maker's own viewer on this device; see (d) | tview, realsense-viewer, odrivetool, Dynamixel Wizard, pylon Viewer, MVS, OBSBOT Center |
| `check_firmware` | Check firmware | query | installed vs latest known | Dynamixel Wizard (asterisk), rs fw recommended, moteus releases |
| `update_firmware` | Update firmware… | changes | back up config, flash, verify, restore | `moteus_tool --flash`, `rs-fw-update`, ODrive DFU, Dynamixel Firmware Update |

`check_firmware`/`update_firmware` are common to every type that HAS firmware (not compute/encoder).

### (b) Per type extras

| type | name | title | side effect | summary | evidence |
|---|---|---|---|---|---|
| can_bus | `scan_ids` | Find devices (scan CAN IDs) | query | list every id that answers, vs the expected list | Dynamixel Wizard Scan, moteus `discover()`/`moteus_find_ids.py`, CANopen LSS Fastscan |
| can_bus | `stop_all` | Stop all | interrupts | stop every motor on this bus now | `moteus_tool --stop`, CANopen NMT Stop to node 0 |
| can_bus | `identify_each` | Identify each device (wiggle) | moves | run each answering device's `identify` in id order | RobotDx "Identify (wiggle each board)" |
| servo | `calibrate` | Run calibration… | moves | vendor motor/encoder calibration (rotor spins) | `moteus_tool --calibrate`, ODrive FULL_CALIBRATION_SEQUENCE, Dynamixel horn Calibration |
| servo | `set_zero` | Set zero here… | changes | current position becomes zero | `moteus_tool --zero-offset` |
| servo | `clear_faults` | Clear faults | changes | acknowledge latched faults | ODrive `clear_errors()`, moteus stop |
| servo | `set_id` | Change CAN id… | changes | give the device a new bus id | Dynamixel ID/ID Inspection, CANopen LSS configure node-id, `moteus_reassign_id.py` |
| servo | `backup_config` | Back up configuration | query | write the stored config to a file | `--dump-config`, `odrivetool backup-config`, Dynamixel Backup EEPROM |
| servo | `update_config` / `persist_config` / `reset_config` | (RobotDx titles) | changes | restore from file / save live → stored / back to stored/default | `--restore-config`, `conf write`, ODrive `save_/erase_configuration`, Dynamixel Factory Reset |
| servo | `stop_telemetry` | Stop telemetry | interrupts | silence a board left streaming (by tview) | moteus `tel stop` |
| conveyor | as servo minus `set_zero`; `identify` = jog | | | | (moteus-driven) |
| camera (all) | `persist_config` / `reset_config` | | changes | save / load the camera's user set | GenICam `UserSetSave`/`UserSetLoad` (pylon, MVS) |
| camera rgb | `white_balance_once` | Balance white once | changes | one-shot auto white balance, then hold | GenICam `BalanceWhiteAuto=Once` (pylon, MVS) |
| camera (GigE) | `set_ip` | Set IP address… | changes | force a persistent/temporary IP | MVS / pylon IP Configurator (ForceIP) |
| camera rgbd | `calibrate` | Run calibration… | changes | on-chip self/tare calibration, write if better | RealSense on-chip self-calibration |
| camera rgbd | `check_calibration` | Check calibration | query | calibration health score only, no write | RealSense self-cal health check |
| camera hsi | `capture_dark` / `capture_white` | Capture dark / white reference… | changes | record the reference used to normalise spectra | standard line-scan HSI practice (chnspec SDK) |
| gripper | `activate` | Activate… | moves | vendor activation (jaws travel full stroke to learn it) | Robotiq rACT |
| gripper | `clear_faults` | Clear faults | changes | acknowledge a fault, re-arm | Robotiq reset (rACT 0→1) |
| encoder | `identify` | Identify (turn it) | query | watch the value; turn the shaft by hand and see this row move | — (no light/motion) |
| encoder | `set_zero` / `check_signal` | Set zero here… / Check signal | changes / query | zero offset; magnet field strength (AGC) | AS5047/AS5600 AGC registers |
| switch | `identify` (flash), `reset` | as today | changes | | Shelly toggle / reboot |
| compute | none beyond common | | | `identify` not offered (no harmless show) | |

RobotDx already supplies host built-ins `reset_port` and the `reset` recovery ladder: drivers must not re-register them.

### (c) `startup`

- **What:** an ordered tuple of the driver's own utilities, declared as data (`STARTUP = ("check_comms", "check_firmware", "clear_faults", "verify_config", …)`); the result reports each step.
- **Order:** bus first (`check_comms` → `scan_ids` vs expected), then each device in id order (`check_comms` → `check_firmware` report-only → `stop_telemetry` if streaming → `clear_faults` → config diff vs recorded, write live only if different).
- **Idempotent:** a second run writes nothing; every write is guarded by a read-back diff.
- **Auto-run:** only when every step is `query`, or the deployment explicitly opts in to its `changes` steps. Never `moves`: `calibrate`, gripper `activate`, homing stay person-clicked (RobotDx: non-query actions need a human click). This mirrors ros2_control: `on_configure` establishes comms; power (`on_activate`, brakes released) is a separate step.

### (d) `open_console`

- **Name:** keep RobotDx's frozen `open_console`, title "Open console (tview)" — not a new `open_vendor_tool`. Class `interrupts` (it holds the port / stream).
- **Declaration:** data on the type, e.g. `CONSOLE = Console("tview", ("tview", "-t", "{ids}", "--fdcanusb", "{port}"))`, placeholders filled from the `DeviceAddress`; on the bus `{ids}` = every answering id, on a device its own id. realsense-viewer: `("realsense-viewer",)`.
- **Needs a core change:** robot_models `core.py` `_QUALIFIED` lets only `identify` carry a bracket; `open_console` must get the same allowance (RobotDx's validator already has it).

## 2. Bus vs device

**Keep them separate — they already are.** `robot_drivers/can_bus.py` is the bus contract (`CanBus`, read = `CanBusStatus`), implemented by `driver_moteus/fdcanusb_part.py` (`FdcanusbPart`); `servo.py` is one joint, `MoteusServoPart(can_id=…)`. The servo contract is what a controller commands per joint; the bus is the one owner of the transport. What changes: bus-level utilities move to (or are added on) the bus — `scan_ids`, `stop_all`, `identify_each`, `open_console` (all ids), and the bus `startup` that fans out to device startups. Device utilities run *through* the bus's transport (RobotDx: "a board's run is its adapter's, with `--node`"); two openers on one fdcanusb is the known failure.

Precedent: ros2_control's *System* component owns one transport and exposes many joints; CANopen splits network services (NMT broadcast, LSS id assignment) from per-node SDO; Dynamixel SDK's PortHandler (bus) vs per-id PacketHandler calls, and Wizard's Scan is per port.

## 3. Inventory today

- robot_drivers: servo/gripper/conveyor/camera/can_bus/switch = `check_comms, reset, identify`; compute/encoder = `check_comms, reset`. Identify flavours: wiggle, twitch, jog, snapshot (interrupts), address (query), flash (changes).
- Driver packages (driver_moteus, _realsense, _obsbot, _hikrobot, _chnspec, _iot_relay, _computer) only implement `_reset`/`_identify`/`_check_comms` of those; none adds an extra. driver_obsbot read-only mode drops `reset`; driver_moteus conveyor offers identify only in sim.
- RobotDx vocabulary (frozen v0.1/v0.2) already names: check_comms, check_firmware, update_firmware, calibrate, update_config, clear_faults, reboot, stop_all, set_id, open_console, identify, reset_port, reset, set_config, persist_config, reset_config, stop_telemetry. Gap: robot_drivers exposes 3 of them. Note RobotDx has both `reboot` and `reset`; robot_drivers' `reset` = RobotDx `reboot` semantics — worth one alias decision.

## Sources

- mjbots client tools: https://mjbots.github.io/moteus/reference/client-tools/ (`--calibrate`, `--zero-offset`, tview `--target`)
- odrivetool: https://docs.odriverobotics.com/v/latest/interfaces/odrivetool.html (dump_errors, backup/restore-config, clear/erase/save/reboot)
- Dynamixel Wizard 2: https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/ (Scan, ID Inspection, Factory Reset, Reboot, LED, Firmware Update/Recovery, Self-Diagnosis, Backup/Restore EEPROM)
- ros2_control lifecycle: https://control.ros.org/rolling/doc/ros2_control/hardware_interface/doc/lifecycle_of_a_hardware_component.html
- CANopen NMT: https://www.can-cia.org/can-knowledge/canopen/network-management
- From memory, not fetched this session (dev.intelrealsense.com was unreachable): RealSense on-chip self-cal / health check / `hardware_reset()` / `rs-fw-update`; GenICam SFNC `UserSetSave`, `BalanceWhiteAuto=Once`, GigE ForceIP; Robotiq rACT activation; CiA 305 LSS Fastscan.
