# System

The chain from a physics model to a component on the robot's ports, and where this package sits in it
([PEP 0002](../peps/0002-robot-drivers-owns-the-outside.md)).

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart LR
  part[(RobotPart<br/>robotparts: datasheet, SKU)] -.describes.-> vendor
  model["RobotModel<br/>robot_models: JOINT_MODEL / CAMERA_MODEL<br/>and the models behind them"] --> twin
  subgraph vendor["&lt;Vendor&gt;Driver (driver_moteus, driver_realsense, ...)"]
    twin["twin backend<br/>(the vendor's firmware copied,<br/>on the standard model)"]
    real["real backend<br/>(the device)"]
  end
  vendor --> protocol["RobotDriver<br/>robot_drivers: SERVO, CAMERA_*, ...<br/>+ the D0-D3 rulers"]
  protocol --> component["RobotComponent<br/>robot_components / like_keras<br/>(robot_components.component)"]
  component --> deployment[["deployment / system<br/>owns the hardware interface:<br/>shared world, bus, clock"]]
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| Outside contracts | one protocol + `Contract` per part type: what a driver reads, takes, is set with, and runs | `src/robot_drivers/servo.py`, `camera.py`, `gripper.py`, `conveyor.py`, `encoder.py`, `compute.py`, `computer_parts.py`, `can_bus.py` |
| Stock drivers | a textbook firmware with no vendor (`GenericFOCDriver`, one implementation of the `FocDriver` type, docs/peps/0004; `GenericCamera`); `Ideal*` = it over the M0 models; adapters over any `HardwareInterface` | `generic.py`, `foc.py`, `ideal.py`, `adapters.py` |
| Rulers | one conformance suite per type; `DriverSpec` + `DriverRulers`, inherited by every driver | `conformance.py`, `driver_spec.py`, `driver_rulers.py`, `replay.py` |
| The ladder | D0-D3 as code (D3: the Protocol), the D1 message round trip, the twin-on-the-standard-model rule | `ladder.py` |
| Component | deprecated shim over `robot_components.component` | `component.py` |
| Registry | every declared driver's ladder from real runs, as a ledger, a page and a CLI | `registry.py` |

A part stops at its component (`part.component(backend=real|twin)`). The hardware interface belongs to the deployment,
which owns the shared world, the bus and the clock, so there is no part-level `to_hardware_interface()` here.
