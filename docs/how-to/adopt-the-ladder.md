# Adopt the ladder in a driver

1. Describe the driver once, as a `DriverSpec`: its contract, its twin, and the standard model the twin runs on.

    ```text
    from robot_drivers import SERVO
    from robot_drivers.driver_spec import DriverSpec
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    SPEC = DriverSpec(
        name="my servo",
        contract=SERVO,
        parts={"twin": lambda: MyServoPart(MyFirmwareTwin(model=RigidJointModel()))},
        inner=lambda: joint_model_part(RigidJointModel(), name="hinge"),   # the twin's standard model
        replay_bundle=Path("docs/evidence"),                              # recorded real sessions (D2)
        messages=MY_CODEC,                                                # robot_msgs <-> vendor (D1)
    )
    ```

2. Inherit the rulers in `tests/test_driver_rulers.py`:

    ```text
    from robot_drivers.driver_rulers import DriverRulers

    class TestMyServoRulers(DriverRulers):
        spec = SPEC
    ```

3. Declare the driver for the registry in `robot-driver.toml` at the repo root:

    ```text
    schema = "robot-driver/1"

    [[driver]]
    name = "driver_my_servo"
    part_types = ["servo"]
    rulers = "tests/test_driver_rulers.py::TestMyServoRulers"
    backend = "twin"
    ```

What runs: D2 (conformance on the twin, the replay, a doctored recording and a deaf twin held red), the twin on the
standard model, D1 once `messages` is declared, D3 (the twin satisfies its part type's Protocol, `robot_components.driver_protocols`; the last driver rung). D0 needs
the device and skips, saying so. The component and RobotDx are judged in robot_components (`ComponentRulers`, C0-C2),
not here.
```mermaid
flowchart LR
  spec[1. DriverSpec] --> rulers[2. DriverRulers test class]
  rulers --> toml[3. robot-driver.toml]
  toml --> registry[robot-drivers registry]
  rulers --> d2[D2 conformance, replay, doctored recording]
  rulers --> d1[D1 codec, once messages is declared]
  rulers --> d3[D3 protocol check]
  rulers -.-> d0[D0 needs the device and skips, saying so]
```

