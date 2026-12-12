"""The driver success ladder, D0-D3, in one place: what each level means, its oracle, and the ruler that judges it.

    from robot_drivers.ladder import LEVELS, standard_messages
    from robot_drivers import SERVO

    for level in LEVELS:
        print(level.key, level.title, "->", level.ruler)
    print([kind.__name__ for kind in standard_messages(SERVO)])   # D1: the messages every servo driver converts

| level | what | oracle | ruler (in `DriverRulers`) |
|---|---|---|---|
| D0 | vendor only: the maker's SDK alone, no wrapping | the device | the gate runs the driver's examples/00_vendor_only.py on each claimed device plugged in (opt-in: `--hardware` / `ROBOT_DRIVERS_HARDWARE=1`; `robot_drivers.vendor_only`) |
| D1 | our driver: robot_msgs <-> vendor types and back, the type's standard message set | the round trip | `test_d1_*` over `DriverSpec.messages` |
| D2 | firmware twin: a recorded real session replays with every accept / reject / clamp identical (physics not compared) | the device's recorded replies | `test_twin_conformance`, `test_recorded_sessions_replay_identically`, ... |
| D2-twin | the twin runs on the STANDARD robot_models model of its part type, through the inner contract, and USES it: commanded through the outside, the model inside the running twin is what moves and `read()` reads it | robot_models' inner contract + conformance | `test_the_twin_runs_on_the_standard_model`, `test_inner_model_conformance`, `test_the_twin_moves_its_model` (+ its decoy mutant) |
| D3 | protocol: the driver satisfies its part type's Protocol (robot_components.driver_protocols), every call answering with the contract's types | the Protocol + the contract | `test_d3_protocol` (`check_protocol`) |

The ladder ENDS at the Protocol (Zach, 2026-12-11): "the driver run kind of ends once you wrap it with the driver
protocol ... The driver shouldn't really depend on the component stuff ... it's not really up for the driver to have to
focus on getting the components to show up in robot.dx either then. That is part of this job ... more Unix philosophy".
The old D3 (the driver inside its like_keras component) and D4 (RobotDx fills every tab) are robot_components' component
ladder now, C0 wraps / C1 ports / C2 RobotDx (`robot_components.ladder`), judged per component type there.

WHY one module (Zach, 2026-12-10): "we just make different protocols for the drivers and the acceptance tests for each
of them ... anything that implements the protocol we can test it via the same thing!" The levels were a table copied
into every driver README; here they are code, and `DriverRulers` runs every level that can run off the device.
"""

from __future__ import annotations

import dataclasses
import importlib.util
import sys
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

from robot_msgs.sensor import CameraInfo
from robot_msgs.std.diagnostic_record import MODES

from robot_models.interfaces.core import Contract, same_value


@dataclass(frozen=True)
class Level:
    """One rung of the driver ladder."""

    key: str
    title: str
    what: str
    oracle: str
    ruler: str
    off_device: bool  # False: the ruler needs the real device or a host, so DriverRulers skips it with this reason


LEVELS: tuple[Level, ...] = (
    Level("D0", "vendor only", "the maker's SDK alone, no wrapping", "the device",
          "the driver's own gated example (examples/00_vendor_only.py), run on each claimed device plugged in now "
          "(robot_drivers.vendor_only; opt-in: robot-drivers status --run --hardware)", off_device=False),
    Level("D1", "our driver", "robot_msgs <-> the vendor's types and back, for the part type's standard messages",
          "the round trip", "test_d1_messages_round_trip, test_d1_covers_the_standard_messages, "
          "test_d1_a_lossy_codec_fails", off_device=True),
    Level("D2", "firmware twin", "a recorded real session replays identically: every accept / reject / clamp "
          "(physics not compared); the twin runs on the standard robot_models model of its type, and moves it",
          "the device's recorded replies; robot_models' inner contract",
          "test_twin_conformance, test_recorded_sessions_replay_identically, test_the_twin_runs_on_the_standard_model, "
          "test_inner_model_conformance, test_the_twin_moves_its_model", off_device=True),
    # WHY the last rung (Zach, 2026-12-11: "all the drivers need to do now is ... make sure they work alone, make sure
    # they can twin each other, and ... work through the protocol"): the component rungs are robot_components' C0-C2.
    Level("D3", "protocol", "the driver satisfies its part type's Protocol (robot_components.driver_protocols): every "
          "call and attribute, each call answering with the contract's types", "the Protocol + the contract",
          "test_d3_protocol", off_device=True),
)
LEVEL = {level.key: level for level in LEVELS}


_PROTOCOLS_HINT = ("D3 checks the driver against robot_components.driver_protocols: install robot-components "
                   "(pip install 'robot-drivers[component]')")


def driver_protocols() -> ModuleType:
    """robot_components.driver_protocols WITHOUT importing robot_components (whose package imports like_keras): the
    already-imported module when there is one, else the file loaded by path under a private name.

    WHY by path (2026-12-11): the driver ladder is plain Python and never imports like_keras; driver_protocols.py is
    stdlib + robot_msgs only (robot_components' tests/test_import_direction.py holds it there), so loading that one file is
    the lightest way to judge a driver against the one Protocol definition, with no second copy of it here."""
    loaded = sys.modules.get("robot_components.driver_protocols")
    if loaded is not None:
        return loaded
    private = sys.modules.get("_robot_drivers_driver_protocols")
    if private is not None:
        return private
    spec = importlib.util.find_spec("robot_components")  # locates the package; runs none of it
    if spec is None or not spec.submodule_search_locations:
        raise ImportError(_PROTOCOLS_HINT)
    path = Path(next(iter(spec.submodule_search_locations))) / "driver_protocols.py"
    if not path.is_file():
        raise ImportError(f"{_PROTOCOLS_HINT}: {path} is missing")
    file_spec = importlib.util.spec_from_file_location("_robot_drivers_driver_protocols", path)
    module = importlib.util.module_from_spec(file_spec)
    sys.modules[file_spec.name] = module
    file_spec.loader.exec_module(module)
    return module


def check_protocol(driver: Any, contract: Contract) -> None:
    """D3: `driver` satisfies its part type's Protocol (robot_components.driver_protocols.protocol_for(contract.key)):
    every call and attribute, and `status()`, `settings()`, `read()`, `utilities()` answer with the contract's types.
    Raises AssertionError naming what is wrong. How the calls BEHAVE (configure accepts and refuses, a command moves it,
    the utilities run) is D2's conformance suite, already run on the same twin; this rung is the shape a component
    relies on."""
    protocols = driver_protocols()
    protocol = protocols.protocol_for(contract.key)
    who = f"{type(driver).__name__} (a {contract.key!r} driver)"
    missing = protocols.missing_calls(driver, protocol)
    assert not missing, f"{who}: lacks {list(missing)} of {protocol.__name__}"
    status = driver.status()
    assert status in MODES, f"{who}: status() is {status!r}, not one of {MODES}"
    settings = driver.settings()
    assert isinstance(settings, contract.settings_type), (
        f"{who}: settings() is a {type(settings).__name__}, not {contract.settings_type.__name__}")
    value = driver.read()
    assert isinstance(value, contract.read_type), (
        f"{who}: read() is a {type(value).__name__}, not {contract.read_type.__name__}")
    names = {utility.name for utility in driver.utilities()}
    lacking = [name for name in contract.utilities if name not in names]
    assert not lacking, f"{who}: utilities() lacks {lacking} of the {contract.key} contract's {list(contract.utilities)}"


def standard_messages(contract: Contract) -> tuple[type, ...]:
    """The robot_msgs types every driver of this part type converts (D1): what it reads, what it is commanded with,
    its settings, and a camera's optics."""
    kinds = [contract.read_type]
    if contract.command_type is not None:
        kinds.append(contract.command_type)
    kinds.append(contract.settings_type)
    if contract.part_type == "camera":
        kinds.append(CameraInfo)
    return tuple(dict.fromkeys(kinds))


@dataclass(frozen=True)
class MessageCodec:
    """A driver's D1 layer: robot_msgs <-> its vendor's types.

    - ``samples``: robot_msgs messages, at least one of every `standard_messages(contract)` type;
    - ``to_vendor`` / ``from_vendor``: one message to the vendor's value and back (the driver's own conversions,
      e.g. driver_moteus.messages); ``from_vendor`` takes the vendor value and the robot_msgs type it should become.
    """

    samples: Sequence[Any]
    to_vendor: Callable[[Any], Any]
    from_vendor: Callable[[Any, type], Any]


def same_message(a: Any, b: Any) -> bool:
    """Field by field, numbers and arrays to `same_value`'s tolerance; the header is not compared (a stamp is the
    driver's to set)."""
    if type(a) is not type(b):
        return False
    if dataclasses.is_dataclass(a):
        return all(same_message(getattr(a, f.name), getattr(b, f.name))
                   for f in dataclasses.fields(a) if f.name != "header")
    if isinstance(a, (tuple, list)) and not hasattr(a, "shape"):
        return len(a) == len(b) and all(same_message(x, y) for x, y in zip(a, b, strict=True))
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(same_message(a[k], b[k]) for k in a)
    # WHY (2026-12-11, the D1 codec lane): NaN is a real message value (a moteus stop's position is NaN), so a round
    # trip that keeps NaN where NaN went in is lossless. Only here: replay/conformance keep same_value's NaN != NaN.
    if _all_nan(a) and _all_nan(b) and np.shape(a) == np.shape(b):
        return True
    if hasattr(a, "shape") or hasattr(b, "shape"):
        try:
            left, right = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        except (TypeError, ValueError):
            return same_value(a, b)
        return left.shape == right.shape and bool(np.allclose(left, right, rtol=1e-9, atol=1e-12, equal_nan=True))
    return same_value(a, b)


def _all_nan(value: Any) -> bool:
    try:
        return bool(np.all(np.isnan(np.asarray(value, dtype=float))))
    except (TypeError, ValueError):
        return False


def round_trip_mismatches(codec: MessageCodec) -> list[str]:
    """Each sample that does not come back equal from robot_msgs -> vendor -> robot_msgs ([] = all identical)."""
    found = []
    for index, message in enumerate(codec.samples):
        try:
            back = codec.from_vendor(codec.to_vendor(message), type(message))
        except Exception as error:  # noqa: BLE001  WHY: a conversion that raises is a mismatch, named, not a crash
            found.append(f"sample {index} ({type(message).__name__}): raised {error!r}")
            continue
        if not same_message(message, back):
            found.append(f"sample {index} ({type(message).__name__}): {message!r} came back as {back!r}")
    return found


def missing_messages(codec: MessageCodec, contract: Contract) -> tuple[str, ...]:
    """The standard message types of `contract` with no sample in `codec`."""
    have = {type(message) for message in codec.samples}
    return tuple(kind.__name__ for kind in standard_messages(contract) if kind not in have)


def lossy(codec: MessageCodec) -> MessageCodec:
    """The mutant: a codec whose way back returns a blank message of the right type (D1's held-red case)."""

    def blank(_vendor: Any, kind: type) -> Any:
        return kind()

    return dataclasses.replace(codec, from_vendor=blank)


def model_is_standard(part: Any) -> str | None:
    """None when `part` (the twin's physics, as `DriverSpec.inner` builds it) is a robot_models part over a robot_models
    model; else why not."""
    module = type(part).__module__
    if not module.startswith("robot_models."):
        return f"the twin's physics is a {type(part).__module__}.{type(part).__name__}, not a robot_models part"
    model = getattr(part, "model", None)
    if model is not None and not type(model).__module__.startswith("robot_models."):
        return f"the model behind it is {type(model).__module__}.{type(model).__name__}, not a robot_models model"
    return None


__all__ = ["LEVEL", "LEVELS", "Level", "MessageCodec", "check_protocol", "driver_protocols", "lossy", "missing_messages", "model_is_standard",
           "round_trip_mismatches", "same_message", "standard_messages"]
