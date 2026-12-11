"""Each contract's page names only fields its message types have, and the checker catches every way one can be wrong.

Held red: each planted page below breaks one rule and must be reported, so a checker that passes everything cannot pass
this file (docs/peps/0007-page-described-as-data.md).
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest
from robot_msgs import Msg

from robot_drivers import SWITCH_LIGHT
from robot_drivers import CAMERA_HYPERSPECTRAL, CAMERA_RGB, CAMERA_RGBD, COMPUTE, CONTRACTS, ENCODER, SERVO, ComputerSettings, ComputerState, IdealComputer
from robot_drivers.compute import ReaderSettings
from robot_drivers.can_bus import CAN_BUS
from robot_drivers.computer_parts import (
    COMPUTER_PARTS,
    CPU,
    DISK,
    FAN,
    GPU,
    MEMORY,
    NETWORK_INTERFACE,
    DiskState,
    GpuState,
)
from robot_drivers.ideal import IdealCpu, IdealDisk, IdealFan, IdealGpu, IdealMemory, IdealNetworkInterface
from robot_drivers.page import (
    CommandForm,
    Custom,
    Field,
    Link,
    Page,
    Plot,
    Section,
    SettingsForm,
    Stream,
    Values,
    check_page,
    page_problems,
    resolve,
)

PAGED = [SERVO, CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL, COMPUTE, CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE, CAN_BUS,
         SWITCH_LIGHT]


@pytest.mark.parametrize("contract", PAGED, ids=lambda c: c.key)
def test_every_standard_page_fits_its_contract(contract) -> None:
    assert page_problems(contract) == []
    check_page(contract)


def test_a_contract_without_a_page_is_a_problem_never_a_pass() -> None:
    unpaged = [c for c in CONTRACTS.values() if c.page is None]
    assert unpaged, "every contract has a page now: drop this test's premise"
    for contract in unpaged:
        assert page_problems(contract) == [f"{contract.key} has no page"]


def _one(panel, *, title: str = "S") -> Page:
    return Page("planted", (Section(title, (panel,)),))


PLANTED = [
    ("a field the state does not have", SERVO, _one(Values(title="v", fields=(Field("torque", "N.m"),))), "no field 'torque'"),
    ("a nested field that is not there", COMPUTE, _one(Plot(title="p", fields=(Field("clock.voltage", "V"),))),
     "no field 'voltage'"),
    ("a path through a list", DISK, _one(Values(title="v", fields=(Field("mountpoints.used", "B"),))),
     "is not a message with fields"),
    ("a plot of text", COMPUTE, _one(Plot(title="p", fields=(Field("name", "1"),))), "not a number"),
    ("an rgb stream of a depth frame field", CAMERA_RGBD, _one(Stream(title="s", field="header", show="image")), "streams"),
    ("a spectral stream on an rgb camera", CAMERA_RGB, _one(Stream(title="s", field="", show="spectral")), "streams"),
    ("a GPU page naming a fan's field", GPU, _one(Values(title="v", fields=(Field("rpm", "rpm"),))), "no field 'rpm'"),
    ("the computer's page naming a part's field", COMPUTE, _one(Plot(title="p", fields=(Field("cpu.load", "%"),))),
     "no field 'cpu'"),
    ("a link from a number", SERVO, _one(Link(title="l", field="seq")), "not a name"),
    ("a command form on a sensor", COMPUTE, _one(CommandForm(title="c")), "this contract has none"),
    ("a command form naming a missing field", SERVO, _one(CommandForm(title="c", fields=("torque",))), "no field 'torque'"),
    ("a settings form naming a missing field", ENCODER, _one(SettingsForm(title="s", fields=("gain",))), "no field 'gain'"),
    ("a page with no panel", SERVO, Page("empty"), "no panel"),
]


@pytest.mark.parametrize(("contract", "page", "said"), [p[1:] for p in PLANTED], ids=[p[0] for p in PLANTED])
def test_a_wrong_page_is_reported(contract, page, said) -> None:
    problems = page_problems(contract, page)
    assert any(said in problem for problem in problems), problems
    with pytest.raises(ValueError, match="does not fit"):
        check_page(contract, page)


def test_panels_refuse_what_they_cannot_be() -> None:
    with pytest.raises(ValueError, match="needs a unit"):
        Plot(title="p", fields=("load",))
    with pytest.raises(ValueError, match="only shows data"):
        Values(title="v", fields=("name",), side_effect="moves")
    with pytest.raises(ValueError, match="source"):
        Values(title="v", fields=("name",), source="readings")
    with pytest.raises(TypeError, match="tuple of fields"):
        Values(title="v", fields="name")
    with pytest.raises(ValueError, match="repeat"):
        Section("s", (Values(title="v", fields=("a",)), Values(title="v", fields=("b",))))
    with pytest.raises(ValueError, match="show"):
        Stream(title="s", show="video")
    with pytest.raises(ValueError, match="to"):
        Link(title="l", field="name", to="usb_port")  # the connection tree is RobotDx's, never a link target


def test_side_effects_say_what_a_panel_does() -> None:
    effects = {type(p).__name__: p.side_effect for p in SERVO.page.panels()}
    assert effects == {"Link": "query", "Plot": "query", "Values": "query", "CommandForm": "moves", "SettingsForm": "changes"}
    assert {p.side_effect for p in COMPUTE.page.panels()} == {"query", "changes"}  # read only: nothing moves


def test_a_part_adds_its_own_panel_on_top_and_the_standard_page_stays() -> None:
    gimbal = Section("Gimbal", (Custom(title="Pan and tilt", plugin="obsbot.gimbal_pad", side_effect="moves"),))
    page = CAMERA_RGB.page.add(gimbal)
    assert page.sections[:-1] == CAMERA_RGB.page.sections and page.sections[-1] == gimbal
    assert page_problems(CAMERA_RGB, page) == []


def test_every_camera_page_differs_only_in_its_stream() -> None:
    pages = [c.page for c in (CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL)]
    assert len({p.sections[1:] for p in pages}) == 1
    assert len({p.sections[0] for p in pages}) == 3


def test_resolve_walks_nested_messages() -> None:
    assert resolve(ComputerState, "clock.offset") is float
    assert resolve(ComputerState, "") is ComputerState
    with pytest.raises(KeyError):
        resolve(ComputerState, "clock.nothing")


# ---------------------------------------------------------------------------------------------------- the COMPUTE state


IDEAL_PARTS = [(CPU, IdealCpu), (MEMORY, IdealMemory), (GPU, IdealGpu), (FAN, IdealFan), (DISK, IdealDisk),
               (NETWORK_INTERFACE, IdealNetworkInterface)]


def test_compute_is_the_machine_itself_and_holds_none_of_its_parts() -> None:
    # Zach, 2026-12-10: "the computer is a part just like any of the other parts ... RAM, GPU, etc each of these are actually
    # their own Part. with their own page and everything"
    assert COMPUTE.command_type is None and "command" not in COMPUTE.calls
    assert "identify" not in COMPUTE.utilities
    fields = {f.name for f in dataclasses.fields(ComputerState)}
    assert fields == {"name", "board", "uptime", "load_average", "clock", "filesystems", "filesystem_total", "filesystem_used",
                      "filesystem_free", "header"}
    assert not fields & {"cpu", "memory", "gpus", "fans", "disks", "networks", "usb_buses"}
    state = IdealComputer("host").read()
    assert len(state.load_average) == 3 and state.filesystems == ("/",)
    assert IdealComputer("host").read().replace() == state


@pytest.mark.parametrize(("contract", "make"), IDEAL_PARTS, ids=[c.key for c, _ in IDEAL_PARTS])
def test_each_computer_part_is_its_own_read_only_part_type(contract, make) -> None:
    assert COMPUTER_PARTS[contract.key] is contract
    assert contract.command_type is None and "identify" not in contract.utilities
    assert issubclass(contract.settings_type, ReaderSettings) and contract.settings_type is not COMPUTE.settings_type
    part = make()
    part.read()
    state = part.read()
    assert isinstance(state, contract.read_type) and isinstance(state, Msg)
    assert contract.read_type.from_dict(state.to_dict()) == state
    assert state.header.stamp > 0.0


def test_the_page_vocabulary_has_no_sub_pages_any_more() -> None:
    # WHY (docs/peps/0010): a page shows one part; nesting is RobotDx's connection tree. Children had no other user.
    import robot_drivers.page as page_module

    assert not hasattr(page_module, "Children")


def test_compute_messages_round_trip_and_are_robot_msgs_messages() -> None:
    # WHY Msg (robotparts PEP 0010 §6 component.wire): like_keras lays out any robot_msgs Msg on the wire.
    computer = IdealComputer("host")
    computer.read()
    state = computer.read()
    assert isinstance(state, Msg) and issubclass(ComputerSettings, ReaderSettings) and issubclass(ReaderSettings, Msg)
    assert ComputerState.from_dict(state.to_dict()) == state
    back = computer.configure(ComputerSettings(sample_period=0.5))
    assert ComputerSettings.from_dict(back.to_dict()) == back
    settings = [c.settings_type for c in (COMPUTE, *COMPUTER_PARTS.values())]
    assert len(set(settings)) == 7  # one per contract: a part's contract is told from its settings type


def test_computer_messages_refuse_bad_values() -> None:
    state = IdealComputer("host").read()
    with pytest.raises(ValueError, match="repeat"):
        state.replace(filesystems=("/", "/"), filesystem_total=np.ones(2), filesystem_used=np.ones(2), filesystem_free=np.ones(2))
    with pytest.raises(ValueError, match="filesystems"):
        state.replace(filesystem_used=np.ones(3))
    with pytest.raises(ValueError, match="1, 5 and 15"):
        state.replace(load_average=np.ones(2))
    cpu = IdealCpu().read()
    with pytest.raises(ValueError, match="logical cores"):
        dataclasses.replace(cpu, logical_cores=99)
    with pytest.raises(TypeError, match="names"):
        DiskState(name="sda", mountpoints=(1,))
    with pytest.raises(ValueError, match="NaN"):
        GpuState(name="g", temperature=float("nan"))
    with pytest.raises(ValueError, match="NaN"):
        state.replace(uptime=float("nan"))
