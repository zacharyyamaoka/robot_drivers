"""`@driver_type`: a part type's protocol IS its contract. Everything the contract says is read off the protocol body; the
decorator adds only what no method can say (the part type, a kind, the viewer page) and stores the robot_models
`Contract` as `Protocol.__contract__`.

    @driver_type("servo", page=SERVO_PAGE)
    @runtime_checkable
    class ServoDriver(Part, Protocol):
        def read(self) -> ServoState: ...
        def command(self, command: ServoCommand) -> None: ...
        def settings(self) -> ServoConfig: ...
        def configure(self, changes: ServoConfig) -> ServoConfig: ...

        @utility(title="Identify (wiggle)", effect="moves", summary="a slow +-5 deg wiggle ...")
        def identify(self) -> UtilityResult: ...

    ServoDriver.__contract__   # Contract("servo", ServoDriver, ServoConfig, ServoState, ServoCommand, (...), page=...)
    utilities_of(ServoDriver)  # (Utility("check_comms", ...), Utility("reboot", ...), Utility("identify", ...))

Read from the body: `read()`'s return (the read type), `settings()`'s return (the settings type), `command()`'s argument
(the command type; None when the protocol has no `command`: a sensor), and the standard utilities, one public method
each, marked `@utility` with the metadata a person reads (title, summary, side effect). A utility method is a protocol
member like any call: a driver answers `driver.identify()` as well as `driver.run("identify")`. robot_models'
`PartBase` gives every driver built on it `check_comms()`, `reboot()` and `identify()`, each `run(name)` (robot_models
docs/peps/0016), so no driver repo adds anything to conform.

WHY (Zach, 2026-12-11: "I think instead of like servo all capitals, we should just call like it a servo driver... isn't
the protocol literally the contract?"): the hand-written `SERVO = Contract("servo", Servo, ServoConfig, ...)` repeated
what the protocol already said, and nine of sixteen protocols under-declared it (one generic Camera, untyped computer
part settings), so the Contract was the only place the truth lived. Now the protocol says it once and the Contract,
which robot_models, like_keras components and RobotDx keep reading unchanged, is derived. Zach, same day: utilities are
real methods on the protocol, not a `utilities=` argument. docs/peps/0008.

WHY a decorator and not a bare `contract_of(protocol)` plus a page registry: the part type, kind and page have no home in
a method, and a registry keyed by protocol is a second table to keep in step, the duplication this removes.
"""

from __future__ import annotations

import inspect
import typing
from collections.abc import Callable
from typing import Any, Protocol

from robot_models.interfaces.core import Contract, Utility, UtilityResult

CONTRACT_ATTRIBUTE = "__contract__"
UTILITY_ATTRIBUTE = "__utility__"


class DriverTypeMeta(type(Protocol)):
    """typing's Protocol metaclass, keeping `__contract__` out of the members an implementation must have.

    WHY: `runtime_checkable` treats every name in a protocol's (or any protocol base's) `__dict__` as a member, so a
    protocol that extends a driver type (`class FocDriver(ServoDriver, Protocol)`) would demand `__contract__` of every
    FOC driver and `isinstance` would say no. Setting it after creation is enough for the decorated class itself; this
    metaclass, inherited by every protocol that subclasses one, removes it from theirs. It adds no other behaviour."""

    def __init__(cls, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        _not_members(cls)


def _not_members(cls: type) -> None:
    """Drop `__contract__` and every optional utility (`@utility(optional=True)`) from the members `isinstance` checks.

    WHY optional utilities too (2026-12-11, docs/research/driver-utilities-2026-12-11.md): a type declares its extras
    (`clear_faults`, `scan_ids`, ...) on the protocol so they read with its calls, but no driver repo implements them
    yet; as members they would turn every existing driver into a non-driver. A driver that offers one is judged on it
    by the conformance suite (check_utilities); one that does not is not asked."""
    dropped = {CONTRACT_ATTRIBUTE} | {utility.name for utility in optional_utilities_of(cls, common=False)}
    for slot in ("__protocol_attrs__", "__non_callable_proto_members__"):
        members = getattr(cls, slot, None)
        if isinstance(members, (set, frozenset)) and dropped & members:
            setattr(cls, slot, set(members) - dropped)


OPTIONAL_ATTRIBUTE = "__utility_optional__"

STARTUP = Utility("startup", "Start up", "bring it up: its startup steps in order (check comms first, then what each "
                  "type adds, e.g. clear faults); idempotent, a second run writes nothing; never moves", "changes")
OPEN_CONSOLE = Utility("open_console", "Open console", "launch the maker's own viewer on this device (tview, "
                       "realsense-viewer); it holds the port or stream until it is closed", "interrupts")
COMMON_UTILITIES = (STARTUP, OPEN_CONSOLE)
"""The optional utilities every driver type shares (docs/research/driver-utilities-2026-12-11.md §a): a driver offers
`startup` (`robot_drivers.utilities.StandardUtilities` gives it one) and `open_console` when its maker has a viewer. A
driver's `open_console` title names the tool: "Open console (tview)". WHY not methods on each protocol: the same two
on sixteen protocols would be the duplication docs/peps/0008 removed; they live once, here and on the mixin."""


def utility(*, title: str, effect: str, summary: str,
            optional: bool = False) -> Callable[[Callable[..., Any]], Callable[..., Any]]:
    """Mark a protocol method as one of the type's standard utilities: its name is the method's, `effect` one of
    robot_models' SIDE_EFFECTS ("query", "changes", "moves", "interrupts"). The robot_models `Utility` is checked here,
    when the protocol is defined (a standard name's title, a snake_case name, a summary).

    `optional=True`: the type's extra (a servo's `clear_faults`, a bus's `scan_ids`): declared with its calls, run by
    the conformance suite when a driver offers it, never a member a driver must have (`_not_members`), never in the
    derived description's required `utilities`."""

    def mark(method: Callable[..., Any]) -> Callable[..., Any]:
        setattr(method, UTILITY_ATTRIBUTE, Utility(method.__name__, title, summary, effect))
        setattr(method, OPTIONAL_ATTRIBUTE, bool(optional))
        return method

    return mark


def _declared(protocol: type, optional: bool) -> tuple[Utility, ...]:
    found: dict[str, Utility] = {}
    for klass in reversed(protocol.__mro__):
        for name, member in vars(klass).items():
            marked = getattr(member, UTILITY_ATTRIBUTE, None)
            if isinstance(marked, Utility) and getattr(member, OPTIONAL_ATTRIBUTE, False) is optional:
                found[name] = marked
    return tuple(found.values())


def utilities_of(protocol: type) -> tuple[Utility, ...]:
    """The standard utilities `protocol` requires (its `@utility` methods, a base's first), in declaration order."""
    return _declared(protocol, False)


def optional_utilities_of(protocol: type, *, common: bool = True) -> tuple[Utility, ...]:
    """The optional utilities `protocol` declares: the common ones (`COMMON_UTILITIES`, unless `common=False`), then its
    own `@utility(optional=True)` methods, a base's first."""
    return (COMMON_UTILITIES if common else ()) + _declared(protocol, True)


def _hints(protocol: type, call: str) -> dict[str, Any]:
    function = getattr(protocol, call, None)
    if function is None:
        return {}
    return typing.get_type_hints(function)


def _command_type(protocol: type) -> type | None:
    if not callable(getattr(protocol, "command", None)):
        return None
    parameters = [name for name in inspect.signature(protocol.command).parameters if name != "self"]
    hints = _hints(protocol, "command")
    if not parameters or parameters[0] not in hints:
        raise TypeError(f"{protocol.__name__}.command must type its one argument (the command message)")
    return hints[parameters[0]]


def _concrete(protocol: type, call: str, hint: Any) -> type:
    if not isinstance(hint, type) or hint is Any:
        raise TypeError(f"{protocol.__name__}.{call}() must return a concrete type to derive the contract from, got "
                        f"{hint!r}: declare it on the protocol (one protocol per kind, a typed settings())")
    return hint


def contract_of_protocol(protocol: type, part_type: str, *, page: Any = None, kind: str = "") -> Contract:
    """The robot_models Contract `protocol`'s body describes, with the part type, kind and page."""
    read_type = _concrete(protocol, "read", _hints(protocol, "read").get("return"))
    settings_type = _concrete(protocol, "settings", _hints(protocol, "settings").get("return"))
    declared = utilities_of(protocol)
    for each in declared + optional_utilities_of(protocol, common=False):
        returns = _hints(protocol, each.name).get("return")
        if returns is not UtilityResult:
            raise TypeError(f"{protocol.__name__}.{each.name}() is a utility: it returns UtilityResult, not {returns!r}")
    names = tuple(each.name for each in declared)
    return Contract(part_type, protocol, settings_type, read_type, _command_type(protocol), names, kind=kind, page=page)


def driver_type(part_type: str, *, page: Any = None, kind: str = "") -> Callable[[type], type]:
    """Class decorator: derive the Contract from the protocol's body and store it as `protocol.__contract__`.

    Put it above `@runtime_checkable`. `page` is the viewer page; `kind` a camera's or switch's kind."""

    def decorate(protocol: type) -> type:
        if not getattr(protocol, "_is_protocol", False):
            raise TypeError(f"@driver_type decorates a typing.Protocol; {protocol.__name__} is not one")
        if not getattr(protocol, "_is_runtime_protocol", False):
            raise TypeError(f"@driver_type goes above @runtime_checkable on {protocol.__name__} (drivers are checked "
                            "with isinstance)")
        derived = contract_of_protocol(protocol, part_type, page=page, kind=kind)
        # WHY after creation and through the metaclass (see DriverTypeMeta): never a member a driver must carry.
        if type(protocol) is not DriverTypeMeta:
            protocol.__class__ = DriverTypeMeta
        _not_members(protocol)  # WHY here too: the decorated class itself was made before its metaclass was set
        setattr(protocol, CONTRACT_ATTRIBUTE, derived)
        return protocol

    return decorate


DriverDescription = Contract
"""A driver type's description: its protocol serialized as plain data (part type, protocol, settings / read / command
types, the standard utilities, kind, page). robot_models' `Contract` record under the name it has here.

WHY "description" (Zach, 2026-12-11: the Contract is "just serializing the protocol as raw data"): the protocol is the
contract (docs/peps/0008); this record only describes it, for readers that cannot import a protocol (RobotDx reads it
as `driver_descriptions.json`). WHY an alias and not a class of its own: robot_models owns the record and every reader
(conformance, like_keras components, RobotDx) takes it; renaming the class there is a separate cross-repo change."""


def describe(protocol: type) -> DriverDescription:
    """`protocol`'s description (`protocol.__contract__`), or a TypeError naming the decorator when it is not a driver
    type.

        describe(ServoDriver)   # DriverDescription("servo", ServoDriver, ServoConfig, ServoState, ServoCommand, ...)
    """
    found = getattr(protocol, CONTRACT_ATTRIBUTE, None) if isinstance(protocol, type) else None
    if not isinstance(found, Contract):
        raise TypeError(f"{getattr(protocol, '__name__', protocol)!r} is not a driver type: decorate its protocol with "
                        "@robot_drivers.driver_type(...)")
    return found


contract = describe  # WHY kept: its name before the description rename; DriverTests, check() and driver repos call it


__all__ = ["COMMON_UTILITIES", "CONTRACT_ATTRIBUTE", "OPEN_CONSOLE", "STARTUP", "DriverDescription", "DriverTypeMeta",
           "contract", "contract_of_protocol", "describe", "driver_type", "optional_utilities_of", "utilities_of",
           "utility"]
