"""The CAN bus outside (`can_bus`): a CAN / CAN-FD adapter (the mjbots fdcanusb, a pi3hat bus) read like every other part.

Pendulum Milestone 1 (2026-12-10): the fdcanusb becomes a first-class part with a robot_models contract, so the like_keras
component interface reads it as it reads a servo. Sensor-like: `read()` -> robot_msgs `CanBusStatus`, `settings()` ->
robot_msgs `CanBusSettings`, no `command()`; utilities check_comms, reset, identify in RobotDx's vocabulary.
"""

from __future__ import annotations

import pytest
from robot_msgs.control import CAN_BUS_STATES, CanBusSettings, CanBusStatus, Usb, address_key

from robot_drivers import CAN_BUS, CONTRACTS
from robot_models.interfaces import SIDE_EFFECTS
from robot_drivers.can_bus import UTILITIES, CanBus, IdealCanBus, bus_state
from robot_drivers.conformance import Case, checks, run_case
from robot_drivers.page import page_problems

ADAPTER = Usb(0x0483, 0x5740, serial="272813EF", port_path="7-1")


def test_the_contract_is_registered_under_can_bus_as_a_sensor() -> None:
    assert CONTRACTS["can_bus"] is CAN_BUS
    assert CAN_BUS.protocol is CanBus
    assert CAN_BUS.read_type is CanBusStatus and CAN_BUS.settings_type is CanBusSettings
    assert CAN_BUS.command_type is None and "command" not in CAN_BUS.calls


def test_its_utilities_are_robotdx_standard_names_with_their_side_effects() -> None:
    assert CAN_BUS.utilities == ("check_comms", "reboot", "identify")  # WHY reboot: robot_models PEP 0016
    effects = {utility.name: utility.side_effect for utility in UTILITIES}
    assert effects == {"check_comms": "query", "reboot": "interrupts", "identify": "query"}
    assert all(effect in SIDE_EFFECTS for effect in effects.values())


def test_it_has_a_page_that_fits_its_messages() -> None:
    assert CAN_BUS.page is not None
    assert page_problems(CAN_BUS) == []


@pytest.mark.parametrize(("tx_errors", "rx_errors", "state"), [
    (0, 0, "active"), (95, 95, "active"), (96, 0, "warning"), (0, 96, "warning"), (127, 0, "warning"),
    (128, 0, "passive"), (0, 128, "passive"), (255, 0, "passive"), (256, 0, "bus_off"),
])
def test_bus_state_follows_iso_11898_fault_confinement(tx_errors: int, rx_errors: int, state: str) -> None:
    assert bus_state(tx_errors, rx_errors) == state
    assert state in CAN_BUS_STATES


# ---------------------------------------------------------------------------------------------------- the ideal bus


def test_the_ideal_bus_reads_an_active_bus_at_its_bitrates_naming_its_adapter() -> None:
    bus = IdealCanBus("can0", adapter=ADAPTER)
    status = bus.read()
    assert isinstance(status, CanBusStatus) and status.state == "active"
    assert (status.nominal_bitrate, status.data_bitrate) == (1e6, 5e6)
    assert status.adapter == ADAPTER and status.header.frame_id == "can0"
    assert not hasattr(bus, "command")


def test_the_ideal_bus_counts_frames_one_period_per_read() -> None:
    bus = IdealCanBus("can0", frame_rate_hz=1000.0, period_s=0.01)
    first, second = bus.read(), bus.read()
    assert second.tx_frame_count - first.tx_frame_count == 10 and second.rx_frame_count - first.rx_frame_count == 10
    assert second.header.stamp - first.header.stamp == pytest.approx(0.01)


def test_errors_climb_through_warning_and_passive_to_bus_off_and_reset_recovers() -> None:
    bus = IdealCanBus("can0", tx_errors_per_read=40)
    seen = [bus.read().state for _ in range(8)]  # TEC 0, 40, 80, 120, 160, 200, 240, 280
    assert seen == ["active", "active", "active", "warning", "passive", "passive", "passive", "bus_off"]
    assert bus.reboot().ok
    status = bus.read()
    assert status.state == "active" and status.tx_error_count <= 40


def test_a_classic_can_bus_reports_no_data_bitrate() -> None:
    bus = IdealCanBus("can0")
    bus.configure(CanBusSettings(fd=False))
    assert bus.read().data_bitrate is None


def test_the_ideal_bus_refuses_an_arbitration_bitrate_above_1_mbit() -> None:
    bus = IdealCanBus("can0")
    with pytest.raises(ValueError, match="1 Mbit/s"):
        bus.configure(CanBusSettings(nominal_bitrate=2e6))
    assert bus.settings().nominal_bitrate == 1e6


def test_identify_names_the_adapter_without_touching_the_bus() -> None:
    bus = IdealCanBus("can0", adapter=ADAPTER)
    result = bus.run("identify")
    assert result.ok and result.values["adapter"] == address_key(ADAPTER)


# ---------------------------------------------------------------------------------------------------- conformance


@pytest.mark.parametrize("check", checks(CAN_BUS), ids=lambda c: c.name)
def test_the_ideal_bus_passes_the_conformance_suite(check) -> None:
    case = Case("ideal can bus", CAN_BUS, lambda: IdealCanBus("can0", adapter=ADAPTER),
                refused=CanBusSettings(nominal_bitrate=2e6))
    outcome = next(o for o in run_case(case) if o.check == check.name)
    assert outcome.result in ("pass", "n/a"), outcome.detail


class _DataSlowerThanArbitration(IdealCanBus):
    def _read(self) -> CanBusStatus:
        return super()._read().replace(nominal_bitrate=1e6, data_bitrate=5e5)


def test_a_bus_whose_data_phase_is_slower_than_arbitration_fails_read() -> None:
    case = Case("slow data phase", CAN_BUS, lambda: _DataSlowerThanArbitration("can0"),
                refused=CanBusSettings(nominal_bitrate=2e6))
    failed = {o.check for o in run_case(case) if o.result == "fail"}
    assert failed == {"read"}
