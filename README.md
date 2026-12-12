# robot-drivers

<!-- WHY a card (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"; picked
proposal "A · Card"): the README is the cover page — hero, what it is, quick start, built on, used by. Everything else
(scope, docs map, decisions) lives in docs/. The hero is the first gallery example's first figure,
copied to docs/assets/hero.png on every docs build (tools/mkdocs_hooks/hero.py). The docs home includes the marked
sections verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

![robot-drivers: the servo conformance suite on the stock servo, every check passing](docs/assets/hero.png)

<!-- --8<-- [start:overview] -->
**a driver (any part type) in → the same outside contract and the same D0–D3 acceptance ladder out (ending at the protocol)**

Every robot part type gets three things: a protocol, a generic driver, and the tests.

📖 **[Docs](https://zacharyyamaoka.github.io/robot_drivers/)** · [Gallery](https://zacharyyamaoka.github.io/robot_drivers/gallery/) · [API](https://zacharyyamaoka.github.io/robot_drivers/reference/) · [Decisions](https://zacharyyamaoka.github.io/robot_drivers/peps/)
<!-- --8<-- [end:overview] -->

<!-- WHY here (Zach, 2026-12-11): the calls and robot_msgs types at a glance. Kept equal to servo.py by
tests/test_docs_clickable_types.py; the docs home renders the same class with every type a link. -->
<!-- --8<-- [start:protocol] -->

The servo's protocol, exactly as `src/robot_drivers/servo.py` declares it (its calls, the robot_msgs types they carry, its utilities); every part type has this shape:

```python
@driver_type("servo", page=SERVO_PAGE)
@runtime_checkable
class ServoDriver(Part, Protocol):
    """Anything that drives one servo joint (the generic driver, a vendor's twin, the vendor's real board)."""

    def read(self) -> ServoState: ...

    def command(self, command: ServoCommand) -> None: ...

    def settings(self) -> ServoConfig: ...

    def configure(self, changes: ServoConfig) -> ServoConfig: ...

    @utility(title="Check communication", effect="query",
             summary="read it once and report the joint that answered and how fast")
    def check_comms(self) -> UtilityResult: ...

    @utility(title="Reboot…", effect="interrupts",
             summary="restart it: live settings return to the stored ones, the joint stops")
    def reboot(self) -> UtilityResult: ...

    @utility(title="Identify (wiggle)", effect="moves",
             summary="a slow +-5 deg wiggle about where it is, three cycles at ~1 Hz, then hold where it started")
    def identify(self) -> UtilityResult: ...

    # optional: a driver that offers one is checked on it; one that does not still is a ServoDriver
    @utility(title="Clear faults", effect="changes", optional=True,
             summary="acknowledge latched faults (a tripped watchdog) so the joint answers commands again; no motion")
    def clear_faults(self) -> UtilityResult: ...

    @utility(title="Set zero here…", effect="changes", optional=True,
             summary="where the joint is now reads as zero from here on; it does not move")
    def set_zero(self) -> UtilityResult: ...
```
<!-- --8<-- [end:protocol] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```bash
pip install "robot-drivers @ git+https://github.com/zacharyyamaoka/robot_drivers"
```

```python
from robot_drivers import ServoDriver, GenericServoDriver, check

servo = GenericServoDriver("hinge")
print(isinstance(servo, ServoDriver))
print(servo.read().position)

report = check(ServoDriver, lambda: GenericServoDriver("hinge"))
print(report)
```

```text
True
[0.]
ServoDriver: 16 pass, 0 fail
```
<!-- --8<-- [end:quickstart] -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the contract vocabulary, the inner contracts and the models a twin runs on |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | every message a driver reads, is commanded with and is configured with |
| [robot-components](https://github.com/zacharyyamaoka/robot_components) | ours | the Protocol each driver satisfies (D3, driver_protocols.py loaded by path, no like_keras); the deprecated component shim (optional extra `component`) |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on and pyproject dependencies by tools/package_graph.py; never hand-edit -->
| Part | Kind | Used for |
|---|---|---|
| [driver-computer](https://zacharyyamaoka.github.io/driver-computer/) | ours | dependency |
| [driver-iot-relay](https://zacharyyamaoka.github.io/driver_iot_relay/) | ours | SWITCH_LIGHT, SWITCH_PAGE, the conformance suite, the D1 ladder and the D3 component (PEP 0003) |
| [driver-moteus](https://zacharyyamaoka.github.io/driver_moteus/) | ours | dependency |
| [driver-obsbot](https://zacharyyamaoka.github.io/driver_obsbot/) | ours | the part outsides (CAMERA_RGB) and the shared driver contract, since robot_models PEP 0014 |
| [driver-realsense](https://zacharyyamaoka.github.io/driver_realsense/) | ours | the CAMERA_RGBD outside, the shared driver contract and rulers, and the plugged-camera deployment |
| [robot-components](https://zacharyyamaoka.github.io/robot_components/) | ours | the reference drivers (IdealServo) the quick start and tests run inside a component (dev only) |
| [robot-diagnostics](https://zacharyyamaoka.github.io/robot_diagnostics/) | ours | `dev` group |
| [sim2real](https://github.com/zacharyyamaoka/sim2real) | ours | `dev` group |
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

MIT
