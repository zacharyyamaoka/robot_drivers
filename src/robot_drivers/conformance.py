"""The conformance suite: what any implementation of a part type must pass, the same checks for every maker and backend.

    from robot_drivers import GenericServoDriver, SERVO
    from robot_drivers.conformance import Case, run_case

    case = Case("ideal servo", SERVO, make=lambda: GenericServoDriver("hinge"))
    for outcome in run_case(case):
        print(outcome.check, outcome.result, outcome.detail)

A `Case` names one implementation: its contract (`SERVO`, `CAMERA_RGB`, ...) and `make`, a factory that returns a fresh,
open part (every check builds its own, so one check's state never leaks into the next). `change` is a settings value
`configure` must accept and `refused` one it must refuse; left out, the suite derives them from `settings()` (half of
the first positive supported field; any unsupported field set). A check that has nothing to act on (no derivable refusal,
no `identify` on an encoder) is ``"n/a"``, never a pass.

In pytest, parametrize over `checks(contract)` and call `check.fn(case)`: it raises AssertionError on a failure and
`NotApplicable` when the check has nothing to act on (tests/test_part_conformance.py is the template).

WHY one suite per type and not per backend (Zach, Daily Note 2026-11-29: "all cameras should look the same from the
outside"; docs/peps/0005-part-outsides.md): a grid row is a part type, every implementation of it passes the same checks,
so a MuJoCo twin, an analytical plant and a real board are interchangeable behind the same calls.

The checks touch only the outside (the contract's calls). They run on simulated implementations: an implementation that
is not `simulated` is refused by every check that moves, interrupts or changes it (`moves`, `interrupts`, `changes`
utilities, `command`, `configure`), so the suite cannot be pointed at a real part by accident.
"""

from __future__ import annotations

import inspect
import math
import re
import threading
from collections.abc import Callable, Iterator
from dataclasses import dataclass, fields, replace
from typing import Any

import numpy as np
from robot_msgs.control import GripperCommand, JointCommand, ServoCommand, ServoState, SwitchCommand, SwitchState
from robot_msgs.sensor import CameraInfo, CameraConfig, Image, JointState
from robot_msgs.std import DiagnosticRecord
from robot_msgs.std.diagnostic_record import MODES

from robot_drivers import RgbdFrame, SpectralFrame
from robot_drivers.driver_type import optional_utilities_of
from robot_models.interfaces import Contract, Utility, UtilityResult, same_value, settings_changes, settings_values

# WHY these tolerances: they test that a command has its effect, not a plant's accuracy (that is the grid's job).
SERVO_STEP_RAD = 0.1  # 5.7 deg: big enough to see on any plant, small enough for a capped pendulum to hold
TRACK_FRACTION = 0.25  # the error left after the ticks, as a fraction of the step
TICKS = 300  # 3 s at a 10 ms period
IDENTIFY_RETURN_RAD = math.radians(1.0)  # identify must end where it started (RobotDx: "then hold where it started")
CONVEYOR_SPEED_M_S = 0.1
COLOUR_ENCODINGS = ("rgb8", "bgr8", "rgba8", "bgra8", "mono8", "mono16", "8UC1", "8UC3")
DEPTH_ENCODINGS = ("16UC1", "32FC1")


class NotApplicable(Exception):  # noqa: N818  WHY no "Error": it is an outcome ("n/a"), not a failure
    """The check has nothing to act on for this implementation (reported as ``"n/a"``, never as a pass)."""


@dataclass(frozen=True)
class Case:
    """One implementation under test: a label, its contract, a factory for a fresh open part, and optionally the settings
    `configure` must accept (`change`) and refuse (`refused`)."""

    name: str
    contract: Contract
    make: Callable[[], Any]
    change: Any = None
    refused: Any = None


@dataclass(frozen=True)
class Check:
    name: str
    doc: str
    fn: Callable[[Case], None]


@dataclass(frozen=True)
class Outcome:
    case: str
    check: str
    result: str  # "pass" | "fail" | "n/a"
    detail: str = ""


# ---------------------------------------------------------------------------------------------------- helpers


class _Opened:
    """`with _Opened(case) as part:` a fresh part, closed afterwards whatever happened."""

    def __init__(self, case: Case) -> None:
        self.case = case

    def __enter__(self) -> Any:
        self.part = self.case.make()
        return self.part

    def __exit__(self, *exc: Any) -> None:
        close = getattr(self.part, "close", None)
        if callable(close):
            close()


def _simulated(part: Any) -> None:
    if part.simulated is not True:
        raise NotApplicable(f"{part.name!r} is not simulated: the suite never moves, interrupts or changes a real part")


def _actuator(case: Case) -> bool:
    return case.contract.command_type is not None


def _tick(part: Any, command: Any) -> Any:
    part.command(command)
    return part.read()


def _scalar(values: Any) -> float:
    return float(np.asarray(values, dtype=float).reshape(-1)[0])


def _blank(settings_type: type) -> Any:
    """The settings type with nothing set, or None for a WHOLE-VALUE settings type: one with required fields, which a
    `configure` takes complete (robot_msgs CameraInfo, the camera_model contract's optics; docs/peps/0011)."""
    try:
        return settings_type()
    except TypeError:
        return None


def _derived_change(part: Any, case: Case) -> Any:
    if case.change is not None:
        return case.change
    current = part.settings()
    for name, value in settings_values(current).items():
        if isinstance(value, bool) or value is None:
            continue
        if isinstance(value, (int, float)) and value > 0:
            # WHY the current value as the base for a whole-value type: it has no blank; the change is the whole
            # settings with one field halved (every other field as it reads now).
            base = _blank(case.contract.settings_type)
            return replace(current if base is None else base, **{name: float(value) * 0.5})
    raise NotApplicable("no positive supported setting to change, and the case names no change")


def _derived_refusal(part: Any, case: Case) -> Any:
    if case.refused is not None:
        return case.refused
    blank = _blank(case.contract.settings_type)
    if blank is None:
        raise NotApplicable("a whole-value settings type has no unset field to derive a refusal from; name one in the case")
    current = part.settings()
    for f in fields(blank):
        if f.name == "header" or getattr(current, f.name) is not None:
            continue
        for probe in (1.0, True):  # a number, else a switch (CameraConfig.auto_exposure)
            try:
                return replace(blank, **{f.name: probe})
            except (TypeError, ValueError):
                continue
    raise NotApplicable("every setting is supported and the case names no refused value")


def _same_settings(a: Any, b: Any) -> list[str]:
    va, vb = settings_values(a), settings_values(b)
    return [name for name in va if not same_value(va[name], vb[name])]


def _position(part: Any) -> float:
    return _scalar(part.read().position)


# ---------------------------------------------------------------------------------------------------- common checks


def _outside_calls(contract: Any) -> tuple[str, ...]:
    """Every call the outside's protocol declares: the contract's calls plus its utility methods (reboot(), identify()).
    WHY (2026-12-11, PEP 0008): utilities became protocol methods; listing only `contract.calls` reported "[] missing"
    for a part that lacked one of them."""
    members = getattr(contract.protocol, "__protocol_attrs__", ())
    return tuple(sorted(set(contract.calls) | {name for name in members if not name.startswith("_")}))


def _missing(part: Any, contract: Any) -> list[str]:
    """The outside's members `part` lacks: a method must be callable, an attribute (`name`, `simulated`) present."""
    protocol = contract.protocol
    return [name for name in _outside_calls(contract)
            if not (callable(getattr(part, name, None)) if callable(getattr(protocol, name, None))
                    else hasattr(part, name))]


def check_surface(case: Case) -> None:
    with _Opened(case) as part:
        assert isinstance(part, case.contract.protocol), (
            f"{type(part).__name__} lacks part of the {case.contract.key} outside: "
            f"{_missing(part, case.contract)} missing")
        assert isinstance(part.name, str) and part.name, f"name must be a non-empty str, got {part.name!r}"
        assert isinstance(part.simulated, bool), f"simulated must be a bool, got {part.simulated!r}"
        if case.contract.kind:
            assert part.kind == case.contract.kind, f"kind {part.kind!r}, the contract is {case.contract.kind!r}"
        if not _actuator(case):
            assert not callable(getattr(part, "command", None)), "a sensor has no command(): it takes settings, never commands"


def check_no_threads(case: Case) -> None:
    before = threading.active_count()
    with _Opened(case) as part:
        part.read()
        part.status()
        part.diagnostics()
        part.settings()
        part.run("check_comms")
    after = threading.active_count()
    assert after == before, f"{after - before} thread(s) left running: the outside is pure and synchronous"


def check_utilities(case: Case) -> None:
    """Every standard utility offered; every OPTIONAL one the part offers declared as its type declares it, and, on a
    simulated part, doing what it says (startup idempotent, set_zero reading zero, the rest ok)."""
    with _Opened(case) as part:
        offered = part.utilities()
        assert isinstance(offered, tuple) and all(isinstance(u, Utility) for u in offered), "utilities() is a tuple of Utility"
        names = [u.name for u in offered]
        assert len(names) == len(set(names)), f"utility names repeat: {names}"
        missing = sorted(set(case.contract.utilities) - set(names))
        assert not missing, f"standard utilities {missing} missing (offers {names})"
        extras = _offered_optional(part, case.contract)
        simulated = part.simulated is True
    # WHY folded into this check, not columns of their own: every driver's matrix keeps its columns and counts
    # ("ServoDriver: 16 pass"), and a driver offering none of them is judged exactly as before.
    if simulated:
        for name in extras:
            _OPTIONAL_RUNS.get(name, _runs_ok)(case, name)


_CONSOLE_TITLE = re.compile(r"^Open console \([^()]+\)$")
SET_ZERO_RAD = 1e-3
"""How far from zero a joint may read right after `set_zero` (a twin that moves between the two calls)."""


def _offered_optional(part: Any, contract: Contract) -> list[str]:
    """The optional utilities `part` offers, each checked against its declaration (side effect, title)."""
    declared = {u.name: u for u in optional_utilities_of(contract.protocol)}
    found = []
    for utility in part.utilities():
        want = declared.get(utility.name)
        if want is None:
            continue
        found.append(utility.name)
        effects = (want.side_effect, "query") if utility.name == "startup" else (want.side_effect,)
        assert utility.side_effect in effects, (
            f"optional utility {utility.name!r} is declared {want.side_effect!r} on {contract.protocol.__name__}; the "
            f"part offers it as {utility.side_effect!r}")
        titled = utility.title == want.title or (utility.name == "open_console" and _CONSOLE_TITLE.match(utility.title))
        assert titled, f"optional utility {utility.name!r} is titled {want.title!r}, not {utility.title!r}"
    return found


def _runs_ok(case: Case, name: str) -> Any:
    with _Opened(case) as part:
        part.read()
        result = part.run(name)
        assert result.ok and result.name == name, f"{name}: {result}"
        return result


def _startup_twice(case: Case, name: str) -> None:
    with _Opened(case) as part:
        part.read()
        first, second = part.run(name), part.run(name)
        assert first.ok and second.ok, f"startup: {first if not first.ok else second}"
        changed = second.values.get("changed", 0)
        assert not changed, f"startup is not idempotent: a second run changed {changed} step(s) ({second.values})"


def _set_zero_reads_zero(case: Case, name: str) -> None:
    with _Opened(case) as part:
        if not (_actuator(case) and hasattr(part.read(), "position")):
            return
        result = part.run(name)
        assert result.ok, f"set_zero: {result}"
        now = _position(part)
        assert abs(now) <= SET_ZERO_RAD, f"after set_zero the joint reads {math.degrees(now):.3f} deg, not 0"


def _console_not_run(case: Case, name: str) -> None:
    """open_console launches the maker's tool: the suite checks its declaration and dry run (check_dry_run) only."""


_OPTIONAL_RUNS = {"startup": _startup_twice, "set_zero": _set_zero_reads_zero, "open_console": _console_not_run}


def check_lifecycle(case: Case) -> None:
    part = case.make()
    try:
        first = part.status()
        assert first in ("initialization", "operational"), f"a fresh part is {first!r}"
        part.read()
        assert part.status() == "operational", f"after a read: {part.status()!r}"
    finally:
        part.close()
    assert part.status() == "offline", f"after close: {part.status()!r}"
    part.close()  # a second close is harmless
    assert part.status() == "offline"


def check_diagnostics(case: Case) -> None:
    with _Opened(case) as part:
        part.read()
        record = part.diagnostics()
        assert isinstance(record, DiagnosticRecord), f"diagnostics() returned {type(record).__name__}"
        assert record.path == part.name, f"record path {record.path!r}, the part is {part.name!r}"
        assert record.mode == part.status() and record.mode in MODES, f"record mode {record.mode!r} vs status {part.status()!r}"
        assert record.level == "ok", f"a healthy simulated part reports {record.level!r}: {record.code} {record.message}"


def check_settings(case: Case) -> None:
    with _Opened(case) as part:
        current = part.settings()
        assert isinstance(current, case.contract.settings_type), (
            f"settings() returned {type(current).__name__}, the contract is {case.contract.settings_type.__name__}")
        assert settings_changes(current), "no supported setting: every part type takes settings (sensors too)"


def check_configure(case: Case) -> None:
    with _Opened(case) as part:
        _simulated(part)
        before = part.settings()
        change = _derived_change(part, case)
        wanted = settings_changes(change)
        back = part.configure(change)
        assert isinstance(back, case.contract.settings_type), f"configure returned {type(back).__name__}"
        wrong = {k: (v, getattr(back, k)) for k, v in wanted.items() if not same_value(getattr(back, k), v)}
        assert not wrong, f"configure did not read back as set: {wrong} (set, read)"
        assert not _same_settings(back, part.settings()), "settings() disagrees with configure's read back"
        moved = [n for n in _same_settings(before, back) if n not in wanted]
        assert not moved, f"configure changed settings it was not asked to: {moved}"


def check_configure_refuses(case: Case) -> None:
    with _Opened(case) as part:
        _simulated(part)
        before = part.settings()
        blank = _blank(case.contract.settings_type)
        if blank is not None:  # a whole-value settings type cannot be empty: there is no change that names nothing
            try:
                part.configure(blank)
            except ValueError:
                pass
            else:
                raise AssertionError("configure() of an empty change must refuse (ValueError): it names nothing")
        try:
            part.configure({"not": "settings"})
        except TypeError:
            pass
        else:
            raise AssertionError("configure() of a non-settings value must refuse (TypeError)")
        refused = _derived_refusal(part, case)
        try:
            part.configure(refused)
        except ValueError:
            pass
        else:
            raise AssertionError(f"configure({settings_changes(refused)}) must refuse (ValueError)")
        drift = _same_settings(before, part.settings())
        assert not drift, f"a refused configure changed {drift}"


def check_check_comms(case: Case) -> None:
    with _Opened(case) as part:
        result = part.run("check_comms")
        assert isinstance(result, UtilityResult), f"run() returned {type(result).__name__}"
        assert result.name == "check_comms" and result.ok and not result.dry_run, f"check_comms: {result}"


def check_unknown_utility(case: Case) -> None:
    with _Opened(case) as part:
        try:
            part.run("no_such_utility")
        except KeyError:
            return
        raise AssertionError("run() of a utility the part does not offer must raise KeyError")


def check_dry_run(case: Case) -> None:
    with _Opened(case) as part:
        part.read()
        risky = [u for u in part.utilities() if u.side_effect != "query"]
        if not risky:
            raise NotApplicable("every utility is a query")
        before, status = part.settings(), part.status()
        # WHY "has a position": an inner camera model is commanded but reads a frame (docs/peps/0011)
        position = _position(part) if _actuator(case) and hasattr(part.read(), "position") else None
        for utility in risky:
            result = part.run(utility.name, dry_run=True)
            assert result.dry_run and result.ok and result.name == utility.name, f"dry run of {utility.name}: {result}"
        assert not _same_settings(before, part.settings()), f"a dry run changed settings {_same_settings(before, part.settings())}"
        assert part.status() == status, f"a dry run changed status {status!r} -> {part.status()!r}"
        if position is not None:
            assert same_value(_position(part), position), "a dry run moved the part"


def _restart_name(contract: Contract) -> str:
    # WHY two names (robot_models docs/peps/0016): an outside restarts with `reboot` (RobotDx's word for restarting a
    # device); an inner model goes back to how it was built with `reset`.
    return "reboot" if "reboot" in contract.utilities else "reset"


def check_reboot(case: Case) -> None:
    """`reboot` (an inner model's `reset`) brings the part back at its initial settings, online and reading."""
    name = _restart_name(case.contract)
    with _Opened(case) as part:
        _simulated(part)
        initial = part.settings()
        part.read()
        part.configure(_derived_change(part, case))
        result = part.run(name)
        assert result.ok and result.name == name, f"{name}: {result}"
        lost = _same_settings(initial, part.settings())
        assert not lost, f"after {name} these settings did not return to the part's initial ones: {lost}"
        assert part.status() != "offline", f"{name} left the part offline"
        part.read()
        assert part.status() == "operational", f"after {name} and a read: {part.status()!r}"


check_reset = check_reboot  # WHY kept: driver repos import it by its old name (driver_moteus test_shared_mujoco_world)


def check_identify(case: Case) -> None:
    if "identify" not in case.contract.utilities:
        raise NotApplicable(f"{case.contract.key} has no harmless way to show itself: no identify (RobotDx's rule)")
    with _Opened(case) as part:
        _simulated(part)
        start = _position(part) if case.contract.part_type == "servo" else None
        result = part.run("identify")
        assert result.ok and result.name == "identify", f"identify: {result}"
        if start is not None:
            end = _position(part)
            assert abs(end - start) <= IDENTIFY_RETURN_RAD, (
                f"identify ended {math.degrees(end - start):.3f} deg from where it started (limit 1 deg)")


# ---------------------------------------------------------------------------------------------------- the streams, by type


def check_read(case: Case) -> None:
    with _Opened(case) as part:
        first = part.read()
        second = part.read()
        kind = case.contract.read_type
        for sample in (first, second):
            assert isinstance(sample, kind), f"read() returned {type(sample).__name__}, the contract is {kind.__name__}"
        _READ_RULES[case.contract.key](part, first)
        stamps = [float(s.header.stamp) for s in (first, second)]
        assert all(math.isfinite(t) for t in stamps), f"stamps {stamps} must be finite"
        assert stamps[1] >= stamps[0], f"stamps go backwards: {stamps}"


def _one_named(part: Any, state: Any, what: str) -> None:
    assert tuple(state.name) == (part.name,), f"{what} names {state.name}, the part is {part.name!r}"
    position = np.asarray(state.position, dtype=float)
    assert position.shape == (1,) and np.isfinite(position).all(), f"{what} position {position}"


def _servo_read(part: Any, state: ServoState) -> None:
    _one_named(part, state, "ServoState")


def _joint_read(part: Any, state: JointState) -> None:
    _one_named(part, state, "JointState")


def _gripper_read(part: Any, state: JointState) -> None:
    _one_named(part, state, "JointState")
    assert _scalar(state.position) >= 0.0, f"a gripper's width is never negative: {state.position}"
    assert state.effort is not None, "a gripper reports its grip force in effort (N)"


def _conveyor_read(part: Any, state: JointState) -> None:
    _one_named(part, state, "JointState")
    assert state.velocity is not None, "a conveyor reports its belt speed in velocity (m/s)"


def _rgb_read(part: Any, image: Image) -> None:
    assert image.encoding in COLOUR_ENCODINGS, f"an rgb camera's frame is colour or mono, got {image.encoding}"


def _joint_model_read(part: Any, state: JointState) -> None:
    _one_named(part, state, "JointState")
    for what in ("velocity", "effort"):
        values = getattr(state, what)
        assert values is not None and np.isfinite(values).all(), f"a joint model reports its {what}: {values}"


def _camera_model_read(part: Any, frame: RgbdFrame) -> None:
    assert frame.color.encoding in COLOUR_ENCODINGS + ("32FC3",), f"colour encoding {frame.color.encoding}"
    assert frame.depth.encoding in DEPTH_ENCODINGS, f"depth encoding {frame.depth.encoding} (16UC1 mm or 32FC1 m)"
    info = part.settings()
    sizes = {"color": (frame.color.width, frame.color.height), "depth": (frame.depth.width, frame.depth.height)}
    wrong = {k: v for k, v in sizes.items() if v != (info.width, info.height)}
    assert not wrong, f"frame size {wrong} differs from the optics (settings) {info.width}x{info.height}"


def _rgbd_read(part: Any, frame: RgbdFrame) -> None:
    assert frame.color.encoding in COLOUR_ENCODINGS, f"colour encoding {frame.color.encoding}"
    assert frame.depth.encoding in DEPTH_ENCODINGS, f"depth encoding {frame.depth.encoding} (16UC1 mm or 32FC1 m)"


def _spectral_read(part: Any, frame: SpectralFrame) -> None:
    assert frame.data.ndim == 3 and frame.data.shape[2] == len(frame.wavelengths), (
        f"cube {frame.data.shape} with {len(frame.wavelengths)} wavelengths")


def _compute_read(part: Any, state: Any) -> None:
    load_average = np.asarray(state.load_average, dtype=float)
    assert load_average.shape == (3,) and np.all(load_average >= 0.0), f"load average {load_average}"
    assert state.uptime >= 0.0, f"uptime {state.uptime} s"
    for name, total, used, free in zip(state.filesystems, state.filesystem_total, state.filesystem_used, state.filesystem_free,
                                       strict=True):
        assert 0 <= used and 0 <= free and used + free <= total, f"filesystem {name}: used {used} + free {free} > total {total}"


def _cpu_read(part: Any, state: Any) -> None:
    load = np.asarray(state.load, dtype=float)
    assert len(load) == state.logical_cores >= 1, f"{len(load)} core loads for {state.logical_cores} logical cores"
    assert np.all((load >= 0.0) & (load <= 100.0)), f"core loads {load} must be 0..100 %"


def _memory_read(part: Any, state: Any) -> None:
    assert state.total > 0, f"memory total {state.total} B"
    assert 0 <= state.used <= state.total and 0 <= state.available <= state.total, f"memory {state}"
    assert 0 <= state.swap_used <= state.swap_total or state.swap_total == 0, f"swap {state.swap_used} of {state.swap_total}"


def _percent(what: str, value: Any) -> None:
    if value is not None:
        values = np.atleast_1d(np.asarray(value, dtype=float))
        assert np.all((values >= 0.0) & (values <= 100.0)), f"{what} {values} must be 0..100 %"


def _gpu_read(part: Any, state: Any) -> None:
    _percent("GPU load", state.load)
    _percent("GPU fan duty", state.fan_duty)
    if state.memory_used is not None and state.memory_total is not None:
        assert 0 <= state.memory_used <= state.memory_total, f"GPU memory {state.memory_used} of {state.memory_total}"


def _fan_read(part: Any, state: Any) -> None:
    assert state.rpm is None or state.rpm >= 0.0, f"fan speed {state.rpm} rpm"
    _percent("fan duty", state.duty)


def _rates(what: str, *rates: Any) -> None:
    for rate in rates:
        assert rate is None or rate >= 0.0, f"{what} rate {rate} B/s is negative"


def _disk_read(part: Any, state: Any) -> None:
    assert state.capacity is None or state.capacity > 0, f"drive capacity {state.capacity} B"
    _rates("drive", state.read_rate, state.write_rate)


def _network_interface_read(part: Any, state: Any) -> None:
    assert state.link_speed is None or state.link_speed > 0.0, f"link speed {state.link_speed} bit/s"
    _rates("network", state.receive_rate, state.send_rate)


def _can_bus_read(part: Any, status: Any) -> None:
    from robot_msgs.control import CAN_BUS_STATES  # noqa: PLC0415

    assert status.state in CAN_BUS_STATES, f"bus state {status.state!r} is not one of {CAN_BUS_STATES}"
    if status.nominal_bitrate is not None and status.data_bitrate is not None:
        assert status.data_bitrate >= status.nominal_bitrate, (
            f"data phase {status.data_bitrate} bit/s is slower than arbitration {status.nominal_bitrate} bit/s")


def _switch_read(part: Any, state: SwitchState) -> None:
    """Named for the part, `on` a bool (the stamps never going back is check_read's own rule)."""
    assert tuple(state.name) == (part.name,), f"SwitchState names {state.name}, the part is {part.name!r}"
    assert isinstance(state.on, bool), f"SwitchState.on is {type(state.on).__name__} {state.on!r}, not a bool"


_READ_RULES: dict[str, Callable[[Any, Any], None]] = {
    "servo": _servo_read,
    "camera/rgb": _rgb_read,
    "camera/rgbd": _rgbd_read,
    "camera/hyperspectral": _spectral_read,
    "gripper": _gripper_read,
    "conveyor": _conveyor_read,
    "encoder": _joint_read,
    "compute": _compute_read,
    "cpu": _cpu_read,
    "memory": _memory_read,
    "gpu": _gpu_read,
    "fan": _fan_read,
    "disk": _disk_read,
    "network_interface": _network_interface_read,
    "can_bus": _can_bus_read,
    "joint_model": _joint_model_read,
    "camera_model": _camera_model_read,
    "switch/light": _switch_read,
    "switch_model": _switch_read,
}


def check_camera_info(case: Case) -> None:
    if case.contract.part_type != "camera":
        raise NotApplicable("only a camera has camera_info()")
    with _Opened(case) as part:
        info = part.camera_info()
        assert isinstance(info, CameraInfo), f"camera_info() returned {type(info).__name__}"
        frame = part.read()
        if isinstance(frame, Image):
            sizes = {"image": (frame.width, frame.height)}
        elif isinstance(frame, RgbdFrame):
            sizes = {"color": (frame.color.width, frame.color.height), "depth": (frame.depth.width, frame.depth.height)}
        else:
            sizes = {"cube columns": (frame.data.shape[1], info.height)}
        wrong = {k: v for k, v in sizes.items() if v != (info.width, info.height)}
        assert not wrong, f"frame size {wrong} differs from camera_info {info.width}x{info.height}"


def check_command(case: Case) -> None:
    if not _actuator(case):
        raise NotApplicable("a sensor takes no command")
    with _Opened(case) as part:
        _simulated(part)
        _COMMAND_RULES[case.contract.key](part)
        try:
            part.command(_stray_command(case, part))
        except ValueError:
            return
        raise AssertionError("a command naming another part must be refused with ValueError")


def _stray_command(case: Case, part: Any) -> Any:
    if case.contract.command_type is GripperCommand:
        return {"width": 0.01}  # not a GripperCommand at all
    if case.contract.command_type is SwitchCommand:
        return SwitchCommand(name=(f"not_{part.name}",), on=False)
    if case.contract.command_type is JointCommand:
        return JointCommand(joint=f"not_{part.name}", mode="effort", feedforward_effort=0.0)
    return ServoCommand(name=(f"not_{part.name}",), position=np.array([0.0]))


def _servo_command(part: Any) -> None:
    start = _position(part)
    target = start + SERVO_STEP_RAD
    state = part.read()
    for _ in range(TICKS):
        state = _tick(part, ServoCommand(name=(part.name,), position=np.array([target]), velocity=np.zeros(1)))
    error = abs(_scalar(state.position) - target)
    assert error <= TRACK_FRACTION * SERVO_STEP_RAD, (
        f"after {TICKS} ticks the servo is {math.degrees(error):.3f} deg from a {math.degrees(SERVO_STEP_RAD):.2f} deg step")
    part.command(ServoCommand(name=(part.name,), position=np.array([math.nan]), mode=("stop",)))


def _gripper_command(part: Any) -> None:
    start = _scalar(part.read().position)
    target = start * 0.5
    state = part.read()
    for _ in range(TICKS):
        state = _tick(part, GripperCommand(width=target, max_effort=10.0))
    error = abs(_scalar(state.position) - target)
    assert error <= max(1e-3, TRACK_FRACTION * abs(start - target)), (
        f"after {TICKS} ticks the gripper is {error * 1e3:.2f} mm from {target * 1e3:.2f} mm (started {start * 1e3:.2f} mm)")


def _conveyor_command(part: Any) -> None:
    start = _scalar(part.read().position)
    state = part.read()
    speed = ServoCommand(name=(part.name,), position=np.array([math.nan]), velocity=np.array([CONVEYOR_SPEED_M_S]))
    for _ in range(TICKS):
        state = _tick(part, speed)
    velocity = _scalar(state.velocity)
    assert abs(velocity - CONVEYOR_SPEED_M_S) <= TRACK_FRACTION * CONVEYOR_SPEED_M_S, f"belt at {velocity} m/s, asked 0.1"
    assert _scalar(state.position) > start, "the belt did not travel forward"
    stop = ServoCommand(name=(part.name,), position=np.array([math.nan]), mode=("stop",))
    for _ in range(TICKS):
        state = _tick(part, stop)
    assert abs(_scalar(state.velocity)) <= 0.01, f"a stopped belt still runs at {_scalar(state.velocity)} m/s"


def _joint_model_command(part: Any) -> None:
    """Effort in, motion out: a push beyond friction and gravity turns the joint, reads back as the effort applied, and
    a servoing mode is refused with nothing changed."""
    settings = part.settings()
    push = 1.0 + 2.0 * ((settings.coulomb_nm or 0.0) + (settings.gravity_nm or 0.0))
    start = part.read()
    state = start
    for _ in range(TICKS):
        state = _tick(part, JointCommand(joint=part.name, mode="effort", feedforward_effort=push))
    assert _scalar(state.position) > _scalar(start.position), (
        f"{TICKS} ticks of +{push:g} N.m did not turn the joint forward: {_scalar(start.position)} -> "
        f"{_scalar(state.position)} rad")
    assert _scalar(state.velocity) > 0.0, f"pushed forward, the joint turns at {_scalar(state.velocity)} rad/s"
    assert same_value(_scalar(state.effort), push), f"read back effort {_scalar(state.effort)}, pushed with {push}"
    before = part.read()
    try:
        part.command(JointCommand(joint=part.name, mode="limp"))
    except ValueError:
        pass
    else:
        raise AssertionError("a joint model takes effort only: a 'limp' command must be refused (ValueError)")
    assert part.read() == before, "a refused command changed the model"


def _camera_model_command(part: Any) -> None:
    """Exposure moves the pixels, never the depth: twice the exposure, brighter (the scene must show something)."""
    frames = []
    for exposure_s in (0.0005, 0.001):
        part.command(CameraConfig(exposure_time=exposure_s), None)
        frames.append(part.read())
    dim, bright = (float(np.mean(f.color.data)) for f in frames)
    assert bright > dim, f"doubling the exposure did not brighten the frame (mean {dim:.4g} -> {bright:.4g})"
    assert np.array_equal(frames[0].depth.data, frames[1].depth.data), "the exposure moved the depth"
    assert frames[1].header.stamp > frames[0].header.stamp, "a command renders a new frame: its stamp moves on"


def _switch_command(part: Any) -> None:
    """On, off, on: each reads back as asked (the device's read back, never the last command echoed)."""
    for wanted in (True, False, True):
        part.command(SwitchCommand(name=(part.name,), on=wanted))
        state = part.read()
        assert state.on is wanted, f"commanded on={wanted}, read back on={state.on}"


_COMMAND_RULES: dict[str, Callable[[Any], None]] = {
    "servo": _servo_command,
    "gripper": _gripper_command,
    "conveyor": _conveyor_command,
    "joint_model": _joint_model_command,
    "camera_model": _camera_model_command,
    "switch/light": _switch_command,
    "switch_model": _switch_command,
}


# ------------------------------------------------------------------------------- a twin moves its own model

TWIN_AGREE_FRACTION = 0.01  # the outside and the model inside agree to 1 % of the step (0.057 deg): an encoder's quantum
CAMERA_EXPOSURES_S = (0.0005, 0.001)  # the camera_model rule's pair: twice the exposure, a brighter frame


class NotATwin(NotApplicable):
    """The part has no physics `model` to look inside (a real backend, whose inside is the metal): n/a in the suite;
    ``DriverRulers.test_the_twin_moves_its_model`` fails it when the driver declares an inner seam."""


def _model_of(part: Any) -> Any:
    model = getattr(part, "model", None)
    if model is None:
        raise NotATwin(f"{part.name!r} has no `model`: not a twin (a real backend's inside is the metal)")
    return model


def _inner_reader(part: Any, model: Any, *, joint: bool) -> Callable[[], Any]:
    """`read()` of the model INSIDE the twin through robot_models' inner contract (`InnerModel`), never the twin's own
    bookkeeping: a fresh adapter per read (a bare float joint's JOINT_MODEL wrapper caches its state until commanded).
    A stepped callable keeps its latest output only in the adapter that pushed it, so there the twin's own `inner` is
    read, and only when it wraps this very `model`."""
    from robot_models.interfaces.signatures import InnerModel  # noqa: PLC0415

    from robot_drivers.foc import model_slot  # noqa: PLC0415  WHY lazy: foc imports the twin protocols, which import this

    def adapter() -> InnerModel:
        # WHY model_slot for a joint: a bare float JointModel reads through JOINT_MODEL only once the slot wraps it.
        return model_slot(model, name=part.name) if joint else InnerModel.of(model)

    try:
        fresh = adapter()
    except TypeError as why:
        raise NotATwin(f"{part.name!r}'s `model` is a {type(model).__name__}, not a robot_models model: {why}") from None
    if fresh.mode != "stepped":
        return lambda: adapter().read()
    own = getattr(part, "inner", None)
    if isinstance(own, InnerModel) and own.model is model:
        return own.read
    raise NotApplicable(f"{part.name!r}'s model ({type(model).__name__}) is a stepped callable the twin pushes through no "
                        "`inner` of its own: its output cannot be read back")


# --8<-- [start:twin-model]
def _servo_twin_model(part: Any, model: Any) -> None:
    """Step the servo through its outside; the model inside must have moved the step, and the outside reads it."""
    read_model = _inner_reader(part, model, joint=True)
    # WHY one tick in place first: a stepped model has no output until it is pushed once.
    hold = _position(part)
    state = _tick(part, ServoCommand(name=(part.name,), position=np.array([hold]), velocity=np.zeros(1)))
    outside_start, inside_start = _scalar(state.position), _scalar(read_model().position)
    target = outside_start + SERVO_STEP_RAD
    for _ in range(TICKS):
        state = _tick(part, ServoCommand(name=(part.name,), position=np.array([target]), velocity=np.zeros(1)))
    outside, inside = _scalar(state.position), _scalar(read_model().position)
    moved = inside - inside_start
    assert abs(moved - SERVO_STEP_RAD) <= TRACK_FRACTION * SERVO_STEP_RAD, (
        f"commanded a {math.degrees(SERVO_STEP_RAD):.2f} deg step through the outside: the model inside the twin "
        f"moved {math.degrees(moved):.3f} deg (read() moved {math.degrees(outside - outside_start):.3f} deg): the "
        f"twin does not move its own model")
    # WHY relative to the start: the outside's zero (set_zero, an encoder offset) may sit anywhere in the model's frame.
    disagree = (outside - outside_start) - moved
    assert abs(disagree) <= TWIN_AGREE_FRACTION * SERVO_STEP_RAD, (
        f"read() and the model inside the twin disagree by {math.degrees(disagree):.3f} deg after a "
        f"{math.degrees(SERVO_STEP_RAD):.2f} deg step: the outside does not read the inside")
    part.command(ServoCommand(name=(part.name,), position=np.array([math.nan]), mode=("stop",)))


CAMERA_ALIKE = 0.8  # best-channel rank correlation between read()'s frame and the model's


def _camera_twin_model(part: Any, model: Any) -> None:
    """Set the exposure through the outside; the model inside must render at it, and the outside returns its frame."""
    current = part.settings()
    if current.exposure_time is None:
        raise NotApplicable(f"{part.name!r} takes no exposure_time")
    # WHY manual exposure in the same configure: a camera with auto exposure refuses a fixed time while it is on.
    manual = {} if getattr(current, "auto_exposure", None) is None else {"auto_exposure": False}
    read_model = _inner_reader(part, model, joint=False)
    inside, outside = [], []
    for exposure_s in CAMERA_EXPOSURES_S:
        try:
            part.configure(replace(_blank(type(current)), exposure_time=exposure_s, **manual))
        except ValueError as why:
            raise NotApplicable(f"{part.name!r} refused a {exposure_s} s exposure: {why}") from None
        frame = part.read()
        outside.append((frame.color if isinstance(frame, RgbdFrame) else frame).data)  # an Image's or a cube's pixels
        inside.append(read_model())
    dim, bright = (float(np.mean(f.color.data)) for f in inside)
    assert bright > dim, (
        f"doubled the exposure through the outside ({CAMERA_EXPOSURES_S[0]} -> {CAMERA_EXPOSURES_S[1]} s): the model "
        f"inside the twin did not render brighter (mean {dim:.4g} -> {bright:.4g}): the twin does not render through "
        "its own model")
    for exposure_s, seen, rendered in zip(CAMERA_EXPOSURES_S, outside, inside, strict=True):
        ours, theirs = _channels(seen), _grey(rendered.color.data)
        assert ours[0].shape == theirs.shape, (
            f"at {exposure_s} s the frame read() returns is {ours[0].shape[1]}x{ours[0].shape[0]}, the model inside the "
            f"twin rendered {theirs.shape[1]}x{theirs.shape[0]}")
        # WHY the best channel's |rank correlation|, not equality: the outside develops the model's linear frame through
        # its own ISP (rgb8 or bgr8, gamma, a test card's (level, flipped, 1 - level) mapping, a spectral cube's bands).
        # WHY ranks and 0.8 (2026-12-12): a gamma curve keeps pixel order but not linearity, and a real ISP adds read and
        # shot noise -- driver_realsense's honest twin scores Pearson 0.90-0.96 on the dim test card. A frame NOT drawn
        # by the model scores near 0, so 0.8 still separates "reads the inside" from "renders its own".
        alike = max(_correlation(_ranks(channel), _ranks(theirs)) for channel in ours)
        assert alike >= CAMERA_ALIKE, (
            f"at {exposure_s} s the frame read() returns is not the one the model inside the twin rendered "
            f"(best channel correlation {alike:.3f}): the outside does not read the inside")


def _grey(data: Any) -> np.ndarray:
    """One float per pixel: the channel mean of a colour image, the image itself when it has one channel."""
    values = np.asarray(data, dtype=float)
    return values.mean(axis=-1) if values.ndim == 3 else values


def _channels(data: Any) -> list[np.ndarray]:
    values = np.asarray(data, dtype=float)
    return [values[..., index] for index in range(values.shape[-1])] if values.ndim == 3 else [values]


def _ranks(image: np.ndarray) -> np.ndarray:
    """Each pixel's rank in its image (0 = darkest): what survives any monotonic curve such as gamma."""
    # WHY tied pixels share their mean rank: ordinal ranks would make two flat frames look perfectly alike.
    values, index, counts = np.unique(image.reshape(-1), return_inverse=True, return_counts=True)
    mean_rank = np.cumsum(counts) - (counts + 1) / 2.0
    return mean_rank[index].reshape(image.shape)


def _correlation(a: np.ndarray, b: np.ndarray) -> float:
    """|Pearson correlation| of two images; 0 when either is flat (nothing to correlate)."""
    a, b = a.reshape(-1) - a.mean(), b.reshape(-1) - b.mean()
    scale = float(np.sqrt(np.dot(a, a) * np.dot(b, b)))
    return abs(float(np.dot(a, b))) / scale if scale > 0.0 else 0.0


_TWIN_RULES: dict[str, Callable[[Any, Any], None]] = {"servo": _servo_twin_model, "camera": _camera_twin_model}


def check_twin_model(case: Case) -> None:
    """Twins only: commanded through the outside, the robot_models model INSIDE the twin (`model`) is what moves, and
    `read()` reads it. Declaring a standard model is not using it (Zach, 2026-12-12)."""
    rule = _TWIN_RULES.get(case.contract.part_type)
    if rule is None:
        raise NotApplicable(f"no Twin protocol for a {case.contract.part_type} yet (robot_drivers.twin.TWINS)")
    with _Opened(case) as part:
        _simulated(part)
        rule(part, _model_of(part))
# --8<-- [end:twin-model]


def check_encoder_zero(case: Case) -> None:
    if case.contract.part_type != "encoder":
        raise NotApplicable("only an encoder has a zero offset")
    with _Opened(case) as part:
        _simulated(part)
        offset = part.settings().zero_offset
        if offset is None:
            raise NotApplicable("this encoder does not take a zero offset")
        before = _scalar(part.read().position)
        part.configure(replace(case.contract.settings_type(), zero_offset=offset + 0.1))
        after = _scalar(part.read().position)
        shift = after - before
        assert abs(shift + 0.1) <= 0.01, f"moving the zero by +0.1 rad moved the reading by {shift:+.4f} rad, not -0.1"


# ---------------------------------------------------------------------------------------------------- the suite


_CHECK_NAMES = {"check_reboot": "reset"}

_ALL: tuple[Check, ...] = tuple(
    # WHY the restart check keeps its outcome name "reset" (2026-12-11): driver repos pin check names in their own tests
    # (driver_computer's `{"configure", "reset"} <= passed`, DriverRulers' test ids); it runs `reboot` on an outside.
    Check(_CHECK_NAMES.get(fn.__name__, fn.__name__.removeprefix("check_")), (fn.__doc__ or "").strip(), fn)
    for fn in (
        check_surface, check_no_threads, check_utilities, check_lifecycle, check_diagnostics, check_read,
        check_camera_info, check_command, check_twin_model, check_settings, check_configure, check_configure_refuses, check_check_comms,
        check_unknown_utility, check_dry_run, check_reboot, check_identify, check_encoder_zero,
    )
)


def checks(contract: Contract) -> tuple[Check, ...]:
    """Every check, in the order the matrix shows them. A check that does not apply to `contract` is still listed: it
    reports ``"n/a"``, so every row of the matrix has the same columns."""
    del contract  # the same columns for every type
    return _ALL


def run_case(case: Case) -> Iterator[Outcome]:
    """Each check on `case`, as an Outcome; a check that raises anything but AssertionError / NotApplicable fails too."""
    for check in checks(case.contract):
        try:
            check.fn(case)
        except NotApplicable as why:
            yield Outcome(case.name, check.name, "n/a", str(why))
        except AssertionError as why:
            yield Outcome(case.name, check.name, "fail", str(why))
        except Exception as error:  # noqa: BLE001  WHY: an implementation that raises is failing that check
            yield Outcome(case.name, check.name, "fail", f"{type(error).__name__}: {error}")
        else:
            yield Outcome(case.name, check.name, "pass")


# ---------------------------------------------------------------------------------- inner models, by their signature


@dataclass(frozen=True)
class ModelCase:
    """One inner model under test by its typed function signature (docs/peps/0013): `signature` is
    `signatures.joint_model` or `signatures.camera_model`, `make` a factory for a fresh model, stepped (a callable
    `model(*ports, dt_s=...)`) or free-running (`write(*ports)` / `read()`); `dt_s` the clock a stepped one is driven at.
    A part behind JOINT_MODEL / CAMERA_MODEL goes through `Case` and the suite above instead."""

    name: str
    signature: Callable[..., Any]
    make: Callable[[], Any]
    dt_s: float = 0.001


class _SteppedAsPart:
    """The command rules above, run on a stepped model: `command(*ports)` is one `dt_s` tick, `read()` the latest."""

    def __init__(self, model: Any, dt_s: float) -> None:
        from robot_models.interfaces.signatures import InnerModel  # noqa: PLC0415  WHY lazy: signatures imports core

        self.inner, self.dt_s = InnerModel.of(model), dt_s
        self.name = self.inner.name

    def command(self, *ports: Any) -> None:
        self.inner.push(*ports, dt_s=self.dt_s)

    def read(self) -> Any:
        return self.inner.read()

    def settings(self) -> Any:
        return self.inner.settings()


def _sample_ports(case: ModelCase, name: str) -> tuple[Any, ...]:
    if case.signature.__name__ == "joint_model":
        return (JointCommand(joint=name, mode="effort", feedforward_effort=0.0),)
    if case.signature.__name__ == "camera_model":
        return (CameraConfig(exposure_time=0.004), None)
    if case.signature.__name__ == "switch_model":
        return (SwitchCommand(name=(name,), on=False),)
    raise NotApplicable(f"no sample ports for {case.signature.__name__}")


def _free_running(model: Any) -> bool:
    return callable(getattr(model, "write", None)) and callable(getattr(model, "read", None))


def check_model_signature(case: ModelCase) -> None:
    """Stepped: `conforms` to the signature (ports, clock, settings, output). Free-running: offers `write` and `read`."""
    from robot_models.interfaces.signatures import conforms  # noqa: PLC0415

    model = case.make()
    if _free_running(model):
        return
    shape = model if inspect.isfunction(model) else type(model)
    assert conforms(shape, case.signature), (
        f"{shape.__name__} does not conform to {case.signature.__name__}: ports, dt_s clock, settings and output")


def check_model_output(case: ModelCase) -> None:
    """One push gives the signature's output type; a free-running model reads None (no tick yet) or that type."""
    from robot_models.interfaces.signatures import block_of_signature  # noqa: PLC0415

    wanted = block_of_signature(case.signature).outputs[0].type
    model = case.make()
    name = getattr(model, "name", "model")
    if _free_running(model):
        model.write(*_sample_ports(case, name))
        latest = model.read()
        assert latest is None or isinstance(latest, wanted), f"read() gave {type(latest).__name__}, not {wanted}"
        return
    output = model(*_sample_ports(case, name), dt_s=case.dt_s)
    assert isinstance(output, wanted), f"a call returned {type(output).__name__}, the signature returns {wanted}"


def check_model_physics(case: ModelCase) -> None:
    """Stepped: the part's command rule (effort turns the joint and a servoing mode is refused; exposure brightens and
    never moves the depth), one `dt_s` tick per command. Free-running: n/a (its clock, not ours, moves it)."""
    model = case.make()
    if _free_running(model):
        raise NotApplicable("a free-running model runs on its own clock: the suite cannot tick it")
    part = _SteppedAsPart(model, case.dt_s)
    part.command(*_sample_ports(case, part.name))  # a first state to compare against
    _COMMAND_RULES[case.signature.__name__](part)


_MODEL_CHECKS: tuple[Check, ...] = tuple(
    Check(fn.__name__.removeprefix("check_"), (fn.__doc__ or "").strip(), fn)
    for fn in (check_model_signature, check_model_output, check_model_physics)
)


def run_model_case(case: ModelCase) -> Iterator[Outcome]:
    """Each inner-model check on `case`, as an Outcome (the same verdicts as `run_case`)."""
    for check in _MODEL_CHECKS:
        try:
            check.fn(case)
        except NotApplicable as why:
            yield Outcome(case.name, check.name, "n/a", str(why))
        except AssertionError as why:
            yield Outcome(case.name, check.name, "fail", str(why))
        except Exception as error:  # noqa: BLE001  WHY: a model that raises is failing that check
            yield Outcome(case.name, check.name, "fail", f"{type(error).__name__}: {error}")
        else:
            yield Outcome(case.name, check.name, "pass")


__all__ = ["Case", "Check", "ModelCase", "NotApplicable", "Outcome", "checks", "run_case", "run_model_case"]
