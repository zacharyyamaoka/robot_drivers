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
standard model, D1 once `messages` is declared, D3 (the twin inside its component), D4 (RobotDx's component subscriber,
io-diagnostics `plugins/component_subscriber.py`, reads that component through its exposed like_keras ports and every field
of the type's page must fill; it skips where io-diagnostics is not on the machine, `ROBOTDX_ROOT`). D0 needs the device and
skips, saying so.
