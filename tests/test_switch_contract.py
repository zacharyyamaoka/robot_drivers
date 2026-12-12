"""Acceptance for the `switch` outside (kinds: `light` now; vacuum and air_valve later on the same relay boards).
Written and committed before the code it judges (docs/peps/0003-switch-outside-on-off-with-kinds.md).

Zach, 2026-12-03, on the relay: "the object here is a hardware relay. so its very simple interface just supports on and
off". What must hold:

- IdealSwitch passes the full conformance suite, read and command rules included (only camera_info and encoder_zero
  are n/a), and a switch that ignores its command fails exactly `command`;
- `contract_of` resolves an IdealSwitch to SWITCH_LIGHT, as it resolves an IdealCamera by its kind;
- the watchdog switches it off after its timeout with no command; latched (0) never times out;
- the twin runs on robot_models' standard switch model, and that model passes the inner-model checks;
- D1: the type's standard messages are robot_msgs SwitchState, SwitchCommand, SwitchConfig, and a codec round trip
  over them is judged like a servo's.

    cd ~/robot_drivers && uv run --project . --group dev pytest -q tests/test_switch_contract.py
"""

from __future__ import annotations

import dataclasses

import pytest
from robot_msgs.control import SwitchCommand, SwitchConfig, SwitchState

from robot_drivers import CONTRACTS, SWITCH_LIGHT, IdealSwitch, Switch
from robot_drivers.by_type import CONTRACT_BY_TYPE
from robot_drivers.component import contract_of
from robot_drivers.conformance import Case, ModelCase, checks, run_case, run_model_case
from robot_drivers.ladder import MessageCodec, lossy, missing_messages, round_trip_mismatches, standard_messages
from robot_drivers.page import page_problems
from robot_drivers.switch import SWITCH_KINDS
from robot_models.interfaces import SWITCH_MODEL
from robot_models.interfaces.signatures import SteppedSwitch, switch_model

CASE = Case("ideal switch (light)", SWITCH_LIGHT, lambda: IdealSwitch("lamps"),
            change=SwitchConfig(watchdog_timeout=10.0), refused=SwitchConfig(watchdog_timeout=0.5))
NOT_APPLICABLE = {"camera_info", "encoder_zero", "twin_model"}  # twin_model: a switch has no Twin protocol yet


@pytest.mark.parametrize("check", checks(SWITCH_LIGHT), ids=lambda c: c.name)
def test_ideal_switch_passes_the_full_conformance_suite(check) -> None:
    outcome = next(o for o in run_case(CASE) if o.check == check.name)
    expected = "n/a" if check.name in NOT_APPLICABLE else "pass"
    assert outcome.result == expected, f"{check.name}: {outcome.result}: {outcome.detail}"


def test_the_read_and_command_rules_are_the_suites_own() -> None:
    outcomes = {o.check: o for o in run_case(CASE)}
    assert outcomes["read"].result == "pass", outcomes["read"].detail
    assert outcomes["command"].result == "pass", outcomes["command"].detail


class _Stuck(IdealSwitch):
    """Held red: a relay whose contact is welded open: it takes the command and stays off."""

    def _command(self, command: SwitchCommand) -> None:
        self._state = self.model(None, dt_s=self.period_s)


def test_a_switch_that_ignores_its_command_fails_command() -> None:
    outcomes = {o.check: o.result for o in run_case(dataclasses.replace(CASE, make=lambda: _Stuck("lamps")))}
    assert outcomes["command"] == "fail"


def test_the_outside_is_registered_and_resolved_by_kind() -> None:
    assert SWITCH_KINDS == ("light",)
    assert SWITCH_LIGHT.key == "switch/light" and CONTRACTS["switch/light"] is SWITCH_LIGHT
    assert (SWITCH_LIGHT.read_type, SWITCH_LIGHT.command_type, SWITCH_LIGHT.settings_type) == (
        SwitchState, SwitchCommand, SwitchConfig)
    assert SWITCH_LIGHT.utilities == ("check_comms", "reboot", "identify")  # WHY reboot: robot_models PEP 0016
    assert CONTRACT_BY_TYPE["light"] is SWITCH_LIGHT
    lamps = IdealSwitch("lamps")
    assert isinstance(lamps, Switch) and lamps.kind == "light"
    assert contract_of(lamps) is SWITCH_LIGHT
    with pytest.raises(ValueError, match="kind"):
        IdealSwitch("lamps", "dimmer")


def test_the_page_fits_the_contract() -> None:
    assert page_problems(SWITCH_LIGHT) == []


def test_the_watchdog_turns_it_off_after_the_timeout_with_no_command() -> None:
    lamps = IdealSwitch("lamps", period_s=0.1, watchdog_timeout=1.0)
    lamps.command(SwitchCommand(name=("lamps",), on=True))  # t = 0.1 s, the last command
    seen = [lamps.read().on for _ in range(12)]              # each read is one 0.1 s tick with no command
    assert seen[:9] == [True] * 9 and seen[9:] == [False] * 3
    lamps.command(SwitchCommand(name=("lamps",), on=True))
    assert lamps.read().on is True


def test_a_watchdog_set_by_configure_is_honoured() -> None:
    lamps = IdealSwitch("lamps", period_s=0.5)
    assert lamps.configure(SwitchConfig(watchdog_timeout=2.0)).watchdog_timeout == 2.0
    lamps.command(SwitchCommand(name=("lamps",), on=True))
    assert [lamps.read().on for _ in range(5)] == [True, True, True, False, False]


def test_latched_never_times_out() -> None:
    lamps = IdealSwitch("lamps", period_s=0.1, watchdog_timeout=0.0)
    lamps.command(SwitchCommand(name=("lamps",), on=True))
    assert all(lamps.read().on for _ in range(10_000))


def test_identify_flashes_for_a_second_and_puts_it_back() -> None:
    lamps = IdealSwitch("lamps", period_s=0.1)
    lamps.command(SwitchCommand(name=("lamps",), on=True))
    result = lamps.run("identify")
    assert result.ok and result.values["flashed_s"] == pytest.approx(1.0)
    assert lamps.read().on is True


def test_the_twin_runs_on_robot_models_standard_switch_model() -> None:
    assert type(IdealSwitch("lamps").model) is SteppedSwitch
    assert SWITCH_MODEL.signature is switch_model


def test_the_standard_switch_model_passes_the_inner_model_checks() -> None:
    case = ModelCase("robot_models SteppedSwitch", switch_model,
                     lambda: SteppedSwitch(switching=SwitchConfig(watchdog_timeout=10.0), name="lamps"), dt_s=0.01)
    outcomes = {o.check: (o.result, o.detail) for o in run_model_case(case)}
    assert all(result == "pass" for result, _ in outcomes.values()), outcomes


# ---- D1: the messages every switch driver converts


def _as_vendor(message):
    """A toy vendor (the relay's serial words): every field but the header to a plain dict."""
    return {f.name: getattr(message, f.name) for f in dataclasses.fields(message) if f.name != "header"}


def _from_vendor(vendor, kind):
    return kind(**vendor)


SAMPLES = (SwitchState(name=("lamps",), on=True), SwitchCommand(name=("lamps",), on=False),
           SwitchConfig(watchdog_timeout=10.0))
CODEC = MessageCodec(SAMPLES, _as_vendor, _from_vendor)


def test_d1_a_switch_converts_its_state_command_and_settings() -> None:
    assert standard_messages(SWITCH_LIGHT) == (SwitchState, SwitchCommand, SwitchConfig)
    assert missing_messages(CODEC, SWITCH_LIGHT) == ()
    assert round_trip_mismatches(CODEC) == []
    assert len(round_trip_mismatches(lossy(CODEC))) == len(SAMPLES)
