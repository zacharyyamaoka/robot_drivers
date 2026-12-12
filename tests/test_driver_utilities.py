"""The utilities from docs/research/driver-utilities-2026-12-11.md: common `startup` (idempotent, query-only unless a
deployment opts in, never moves) and `open_console` (the maker's viewer, declared as data); per type, the CAN bus's
`scan_ids` / `stop_all` and the servo's `clear_faults` / `set_zero`. They are OPTIONAL: declared on the protocol, run by
the shared conformance suite when a driver offers them, never demanded of a driver that does not (the five driver repos
keep their outcome).

Acceptance rulers, written red before the code they judge."""

from __future__ import annotations

import sys
import time

import numpy as np
import pytest
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import ServoCommand, ServoConfig

from robot_drivers import (
    CONTRACTS,
    CanBusDriver,
    ComputeDriver,
    GenericCanBusDriver,
    GenericComputeDriver,
    GenericFOCDriver,
    GenericServoDriver,
    ServoDriver,
    catalog,
    check,
    utilities_of,
)
from robot_drivers import servo as servo_module
from robot_models.interfaces.base import ActuatorBase


def _names(utilities):
    return tuple(u.name for u in utilities)


# ---------------------------------------------------------------------------------------------------- declarations


def test_each_type_declares_the_common_then_its_own_optional_utilities():
    from robot_drivers import optional_utilities_of

    assert _names(optional_utilities_of(ServoDriver)) == ("startup", "open_console", "clear_faults", "set_zero")
    assert _names(optional_utilities_of(CanBusDriver)) == ("startup", "open_console", "scan_ids", "stop_all")
    assert _names(optional_utilities_of(ComputeDriver)) == ("startup", "open_console")
    effects = {u.name: (u.title, u.side_effect) for u in
               optional_utilities_of(ServoDriver) + optional_utilities_of(CanBusDriver)}
    assert effects == {
        "startup": ("Start up", "changes"),
        "open_console": ("Open console", "interrupts"),
        "clear_faults": ("Clear faults", "changes"),
        "set_zero": ("Set zero here…", "changes"),
        "scan_ids": ("Find devices (scan CAN IDs)", "query"),
        "stop_all": ("Stop all", "interrupts"),
    }


def test_optional_utilities_are_never_members_a_driver_must_carry():
    for protocol in (ServoDriver, CanBusDriver):
        assert not {"startup", "open_console", "clear_faults", "set_zero", "scan_ids", "stop_all"} & (
            protocol.__protocol_attrs__)
    # the required set, the derived description and the catalog's required utilities are unchanged
    assert _names(utilities_of(ServoDriver)) == ServoDriver.__contract__.utilities == ("check_comms", "reboot", "identify")
    assert CONTRACTS["can_bus"].utilities == ("check_comms", "reboot", "identify")


class _PlainServo(ActuatorBase):
    """A ServoDriver that offers only the required utilities (what every driver repo's driver is today)."""

    settings_type = ServoConfig
    command_type = ServoCommand
    UTILITIES = servo_module.UTILITIES

    def __init__(self, name):
        super().__init__(name)
        self._inside = GenericServoDriver(name)

    def _read(self):
        return self._inside.read()

    def _command(self, command):
        self._inside.command(command)

    def _settings(self):
        return self._inside.settings()

    def _apply(self, changes):
        self._inside.configure(ServoConfig(**changes))

    def _reset(self):
        self._inside.reboot()

    def _identify(self):
        return {}


def test_a_driver_without_any_optional_utility_still_conforms():
    plain = _PlainServo("hinge")
    assert isinstance(plain, ServoDriver) and not hasattr(plain, "clear_faults")
    report = check(ServoDriver, lambda: _PlainServo("hinge"))
    assert report.ok, report.failed


def test_the_quick_start_count_is_unchanged():
    assert str(check(ServoDriver, lambda: GenericServoDriver("hinge"))) == "ServoDriver: 15 pass, 0 fail"


def test_the_catalog_lists_each_types_optional_utilities():
    built = catalog.build()["contracts"]
    assert [u["name"] for u in built["servo"]["optional_utilities"]] == ["startup", "open_console", "clear_faults",
                                                                        "set_zero"]
    assert [u["name"] for u in built["can_bus"]["utilities"]] == ["check_comms", "reboot", "identify"]
    assert all(tuple(u) == catalog.UTILITY_KEYS for entry in built.values() for u in entry["optional_utilities"])


# ---------------------------------------------------------------------------------------------------- the servo


def _with_watchdog():
    """The generic FOC driver at its textbook loop: it has a watchdog (the ideal GenericServoDriver has none)."""
    return GenericFOCDriver("hinge", model=RigidJointModel())


def _trip_watchdog(servo):
    servo.command(ServoCommand(name=(servo.name,), position=np.array([0.0])))
    for _ in range(200):
        servo.tick()
    assert servo.diagnostics().code == "WatchdogTimeout"


def test_the_generic_servo_offers_startup_clear_faults_and_set_zero_and_no_console_by_default():
    names = _names(GenericServoDriver("hinge").utilities())
    assert names[:3] == ("check_comms", "reboot", "identify")
    assert {"startup", "clear_faults", "set_zero"} <= set(names) and "open_console" not in names


def test_clear_faults_clears_a_tripped_watchdog_once():
    servo = _with_watchdog()
    _trip_watchdog(servo)
    first = servo.clear_faults()
    assert first.ok and first.values["changed"] is True
    assert servo.diagnostics().level == "ok"
    second = servo.clear_faults()
    assert second.ok and second.values["changed"] is False


def test_set_zero_makes_here_zero_and_commands_follow_the_new_zero():
    servo = GenericServoDriver("hinge")
    for _ in range(400):
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.3])))
    here = float(servo.read().position[0])
    assert here == pytest.approx(0.3, abs=1e-3)
    result = servo.set_zero()
    assert result.ok and result.values["offset_rad"] == pytest.approx(here)
    assert float(servo.read().position[0]) == pytest.approx(0.0, abs=1e-9)
    for _ in range(100):
        servo.command(ServoCommand(name=("hinge",), position=np.array([0.0])))
    assert float(servo.read().position[0]) == pytest.approx(0.0, abs=1e-3)  # held where it was, not driven back


def test_startup_is_idempotent_and_reports_each_step():
    servo = _with_watchdog()
    _trip_watchdog(servo)
    first = servo.startup()
    assert first.ok and first.values["steps"] == "check_comms,clear_faults" and first.values["changed"] == 1
    second = servo.startup()
    assert second.ok and second.values["changed"] == 0


def test_auto_startup_runs_only_queries_unless_the_deployment_opts_in():
    from robot_drivers import auto_startup

    servo = _with_watchdog()
    _trip_watchdog(servo)
    automatic = auto_startup(servo)
    assert automatic.ok and automatic.values["skipped"] == "clear_faults" and automatic.values["changed"] == 0
    assert servo.diagnostics().code == "WatchdogTimeout"  # left for a person, or a deployment that opts in
    opted_in = auto_startup(servo, opt_in=True)
    assert opted_in.ok and opted_in.values["changed"] == 1 and servo.diagnostics().level == "ok"


def test_startup_never_moves():
    class _MovesOnStartup(GenericServoDriver):
        STARTUP_STEPS = ("check_comms", "identify")

    result = _MovesOnStartup("hinge").startup()
    assert not result.ok and "moves" in result.message


def test_a_query_only_startup_is_offered_as_a_query():
    compute = GenericComputeDriver("box")
    startup = {u.name: u for u in compute.utilities()}["startup"]
    assert startup.side_effect == "query"
    assert compute.startup().ok


# ---------------------------------------------------------------------------------------------------- the CAN bus


def _bus(**options):
    servos = {1: GenericServoDriver("j1"), 2: GenericServoDriver("j2")}
    return GenericCanBusDriver("can0", devices=servos, **options), servos


def test_scan_ids_lists_who_answers_against_what_is_expected():
    bus, _ = _bus(expected_ids=(1, 2, 3))
    result = bus.scan_ids()
    assert result.ok and result.values["ids"] == "1,2" and result.values["count"] == 2
    assert result.values["missing"] == "3" and result.values["unexpected"] == ""


def test_stop_all_stops_every_device_on_the_bus():
    bus, servos = _bus()
    for servo in servos.values():
        servo.command(ServoCommand(name=(servo.name,), position=np.array([0.2])))
    result = bus.stop_all()
    assert result.ok and result.values["stopped"] == 2
    assert all(servo.firmware.command.mode == "stop" for servo in servos.values())


def test_open_console_launches_the_declared_tool_with_the_ids(tmp_path):
    from robot_drivers import Console

    out = tmp_path / "console.txt"
    console = Console("python", (sys.executable, "-c", "import sys; open(sys.argv[1], 'w').write(sys.argv[2])",
                                 str(out), "{ids}"))
    bus, _ = _bus(console=console)
    offered = {u.name: u for u in bus.utilities()}["open_console"]
    assert (offered.title, offered.side_effect) == ("Open console (python)", "interrupts")
    dry = bus.run("open_console", dry_run=True)
    assert dry.ok and dry.dry_run and not out.exists()
    result = bus.open_console()
    assert result.ok and "console.txt" in result.values["command"]
    try:
        deadline = time.monotonic() + 10
        while not out.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert out.read_text() == "1,2"
    finally:
        for process in bus.__dict__.get("_consoles", []):  # the launched viewer, reaped (it exits by itself)
            process.wait(timeout=10)
        assert [process.pid for process in bus.__dict__["_consoles"]] == [int(result.values["pid"])]


def test_a_console_placeholder_the_driver_cannot_fill_fails_the_utility():
    from robot_drivers import Console

    bus, _ = _bus(console=Console("tview", ("tview", "--target", "{nothing_known}")))
    result = bus.open_console()
    assert not result.ok and "nothing_known" in result.message


def test_the_generic_bus_passes_its_suite_with_its_extras():
    assert check(CanBusDriver, lambda: _bus()[0]).ok


# ---------------------------------------------------------------------------------------------------- the suite judges them


def _failed(report):
    return dict(report.failed)


def test_the_suite_fails_a_set_zero_that_does_not_zero():
    class _NoZero(GenericServoDriver):
        def _set_zero(self):
            return {"offset_rad": 0.0}

    def make():
        part = _NoZero("hinge")
        for _ in range(200):
            part.command(ServoCommand(name=("hinge",), position=np.array([0.3])))
        return part

    failed = _failed(check(ServoDriver, make))
    assert "set_zero" in failed.get("utilities", ""), failed


def test_the_suite_fails_a_startup_that_writes_every_time():
    class _Restless(GenericServoDriver):
        def _startup(self):
            values = super()._startup()
            return {**values, "changed": 1}

    failed = _failed(check(ServoDriver, lambda: _Restless("hinge")))
    assert "idempotent" in failed.get("utilities", ""), failed


def test_the_suite_fails_an_optional_utility_declared_with_another_side_effect():
    from robot_models.interfaces.core import Utility

    class _QuietClear(GenericServoDriver):
        UTILITIES = tuple(Utility("clear_faults", "Clear faults", "acknowledge faults", "query") if u.name == "clear_faults"
                          else u for u in GenericServoDriver.UTILITIES)

    failed = _failed(check(ServoDriver, lambda: _QuietClear("hinge")))
    assert "clear_faults" in failed.get("utilities", ""), failed
