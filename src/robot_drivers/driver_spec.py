"""What a driver package declares so robot_models' shared driver rulers can judge it (docs/peps/0008). No pytest here.

A driver (driver_moteus, driver_realsense, driver_obsbot) fills one ``DriverSpec``; its tests then inherit
``robot_drivers.driver_rulers.DriverRulers`` and get the D2+ rulers every driver repeats today:

1. the part type's conformance suite on the firmware twin backend (``robot_drivers.conformance``);
2. every recorded real session in the replay bundle replays identically on the twin (accept / reject / clamp);
3. a doctored recording fails the replay (the ruler can say no);
4. a twin made to ignore its commands FAILS the conformance suite (the mutant is held red);
5. when the driver declares its INNER seam (``inner``: the physics model behind the twin as a part, docs/peps/0011),
   the inner contract's conformance suite on it, and a model made to ignore its commands held red there too.

    from pathlib import Path
    from robot_drivers import SERVO, GenericServoDriver
    from robot_drivers.driver_spec import DriverSpec

    spec = DriverSpec(name="ideal servo", contract=SERVO,
                      parts={"twin": lambda: GenericServoDriver("hinge")},
                      replay_bundle=Path("docs/evidence"))
    print(spec.case().name, [path.name for path in spec.sessions()])

WHY one record per driver (Zach, 2026-12-10, the burger): every driver has "the real thing and a simulated version that
behaves the same"; the rulers that prove it were copied three times, each a little different. The record names only
what differs between drivers; the rulers live once, here.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from functools import reduce
from pathlib import Path
from typing import Any

from robot_models.interfaces.camera_model import CAMERA_MODEL
from robot_drivers.conformance import Case
from robot_models.interfaces.core import Contract
from robot_models.interfaces.joint_model import JOINT_MODEL
from robot_drivers.replay import doctored, load_session, replay_session

TWIN = "twin"

INNER_SEAMS: dict[str, Contract] = {"servo": JOINT_MODEL, "camera": CAMERA_MODEL}
"""An outside's part type -> the inner seam a twin of it pushes on (docs/peps/0011)."""


@dataclass(frozen=True)
class DriverSpec:
    """One driver package, as the shared rulers see it.

    - ``name``: a label for the case and the test ids.
    - ``contract``: the part type's outside (``robot_drivers.SERVO``, ``CAMERA_RGBD``, ...).
    - ``parts``: a factory per backend returning a fresh open part, ``"twin"`` required (the firmware twin behind the
      outside); ``"real"`` and others are listed for the driver's own gated tests, never run by the rulers.
    - ``replay_bundle``: the folder of recorded real sessions (``session_glob`` in it), or None for none yet.
    - ``replay``: the driver's own replay of one recorded session file on a fresh twin, returning its mismatches
      ([] = identical); default: robot_models' outside replay (``robot_drivers.replay``) on ``parts["twin"]``.
    - ``doctored_replay``: the mismatches of a doctored recording (must be non-empty); default: the first recorded
      session with its first configure's verdict flipped.
    - ``mutate_twin``: makes a fresh twin part ignore its commands, in place (``ignore_step("firmware.step")`` for a
      twin whose firmware step is that method); default: the outside's ``command`` and ``configure`` are swallowed.
    - ``change`` / ``refused``: the settings ``configure`` must accept / refuse (``conformance.Case``'s fields).
    - ``inner``: a factory returning a fresh physics model part as the twin builds it (``joint_model_part(model)``,
      ``camera_model_part(model, scene)``), or None: then the inner rulers skip. ``inner_contract`` defaults by the
      outside's part type (``INNER_SEAMS``: servo -> JOINT_MODEL, camera -> CAMERA_MODEL); ``inner_change`` /
      ``inner_refused`` are its case's settings. Every driver's twin runs on the STANDARD robot_models model of its
      part type (``ladder.model_is_standard``): a part type with a standard inner seam and no ``inner`` fails D2-twin.
    - ``messages``: the driver's D1 layer (``ladder.MessageCodec``: robot_msgs <-> vendor types and back over samples of
      the type's standard messages), or None: the D1 rulers skip, saying so.
    - ``software_only``: why this driver has no vendor layer at all (the generic and Ideal drivers: their firmware is
      ours and speaks robot_msgs natively), or None. Set, D1 does not apply and its rulers skip with this reason; it
      cannot be set beside ``messages``. WHY a declaration and not a codec (2026-12-11): a robot_msgs -> robot_msgs
      identity codec would pass D1's round trip while judging nothing; the ladder says "does not apply" instead.
    """

    name: str
    contract: Contract
    parts: Mapping[str, Callable[[], Any]]
    replay_bundle: Path | None = None
    session_glob: str = "*.jsonl"
    replay: Callable[[Path], Sequence[Any]] | None = None
    doctored_replay: Callable[[], Sequence[Any]] | None = None
    mutate_twin: Callable[[Any], None] | None = None
    change: Any = None
    refused: Any = None
    notes: Mapping[str, str] = field(default_factory=dict)
    inner: Callable[[], Any] | None = None
    inner_contract: Contract | None = None
    inner_change: Any = None
    inner_refused: Any = None
    messages: Any = None  # a robot_drivers.ladder.MessageCodec: the driver's D1 conversions, or None (D1 skips)
    software_only: str | None = None  # why there is no vendor layer: D1 does not apply (never beside `messages`)

    def __post_init__(self) -> None:
        if TWIN not in self.parts:
            raise ValueError(f"{self.name}: parts must name a {TWIN!r} backend (the firmware twin); got {sorted(self.parts)}")
        if self.software_only and self.messages is not None:
            raise ValueError(f"{self.name}: a D1 codec (messages) and software_only ({self.software_only!r}) contradict: "
                             "a driver with vendor types converts them; one without has nothing to convert")
        if self.inner is not None and self.inner_contract is None:
            inferred = INNER_SEAMS.get(self.contract.part_type)
            if inferred is None:
                raise ValueError(f"{self.name}: no inner seam is defined under a {self.contract.key!r} outside; name "
                                 f"inner_contract (known: {sorted(INNER_SEAMS)})")
            object.__setattr__(self, "inner_contract", inferred)

    def inner_case(self) -> Case | None:
        """The conformance case for the physics model behind the twin, or None when the driver declares no inner seam."""
        if self.inner is None:
            return None
        return Case(f"{self.name} (inner model)", self.inner_contract, make=self.inner, change=self.inner_change,
                    refused=self.inner_refused)

    def inner_mutant(self) -> Any:
        """A fresh inner model part whose command and configure are swallowed."""
        if self.inner is None:
            raise LookupError(f"{self.name}: no inner seam declared")
        return IgnoringCommands(self.inner())

    def twin(self) -> Any:
        return self.parts[TWIN]()

    def case(self, backend: str = TWIN) -> Case:
        """The conformance case for one backend."""
        return Case(f"{self.name} ({backend})", self.contract, make=self.parts[backend], change=self.change,
                    refused=self.refused)

    def sessions(self) -> list[Path]:
        """The recorded sessions in the bundle, sorted; [] when there is no bundle or it is not on this machine."""
        if self.replay_bundle is None or not Path(self.replay_bundle).is_dir():
            return []
        return sorted(Path(self.replay_bundle).glob(self.session_glob))

    def replay_one(self, path: Path) -> list[Any]:
        """The mismatches of one recorded session replayed on a fresh twin."""
        if self.replay is not None:
            return list(self.replay(path))
        _, exchanges = load_session(path)
        return replay_session(exchanges, self.twin())

    def replay_doctored(self) -> list[Any]:
        """The mismatches of a doctored recording (the ruler that must say no)."""
        if self.doctored_replay is not None:
            return list(self.doctored_replay())
        sessions = self.sessions()
        if not sessions:
            raise LookupError(f"{self.name}: no recorded session to doctor and no doctored_replay given")
        _, exchanges = load_session(sessions[0])
        return replay_session(doctored(exchanges), self.twin())

    def mutant(self) -> Any:
        """A fresh twin that ignores its commands: the driver's own mutation, or the outside swallowed."""
        part = self.twin()
        if self.mutate_twin is not None:
            self.mutate_twin(part)
            return part
        return IgnoringCommands(part)

    def model_mutant(self) -> Any:
        """A fresh twin whose `model` is a decoy: a fresh standard inner model (``inner()``) that nothing pushes on, while
        the outside answers from the twin's own, private model. Declared standard, never used: the mutant
        ``DriverRulers.test_the_twin_moves_its_model`` must catch."""
        if self.inner is None:
            raise LookupError(f"{self.name}: no inner seam declared")
        return UnusedModel(self.twin(), self.inner())


def ignore_step(attribute_path: str) -> Callable[[Any], None]:
    """A ``mutate_twin`` that replaces the method at ``attribute_path`` on the part (``"twin.step"``: the part's
    ``twin`` attribute's ``step``) with one that does nothing: the firmware twin never acts on a command."""
    *owners, method = attribute_path.split(".")

    def mutate(part: Any) -> None:
        owner = reduce(getattr, owners, part)
        if not callable(getattr(owner, method, None)):
            raise AttributeError(f"{type(owner).__name__} has no method {method!r} to mutate ({attribute_path})")
        setattr(owner, method, lambda *arguments, **keywords: None)

    return mutate


class IgnoringCommands:
    """A part whose ``command`` and ``configure`` do nothing (``configure`` reads back the unchanged settings): the
    generic mutant when a driver names no mutation of its own. Everything else passes through."""

    def __init__(self, part: Any):
        self._part = part

    def __getattr__(self, name: str) -> Any:
        return getattr(self._part, name)

    def command(self, command: Any) -> None:
        return None

    def configure(self, settings: Any) -> Any:
        return self._part.settings()


class UnusedModel:
    """A twin that shows `model` (a standard robot_models model) but answers its outside from another, private one: the
    part passes through untouched, only `model` is swapped for `decoy`. Every outside check passes and the declared
    model is standard, so only a ruler that reads the model INSIDE the twin can tell (Zach, 2026-12-12).

    WHY a subclass of the part's own class, built per part: a runtime Protocol's isinstance looks attributes up
    statically (Python 3.12), so a plain forwarding wrapper would already fail `surface` and prove nothing hard."""

    _OWN = frozenset({"_part", "_decoy", "__class__", "__dict__"})

    def __new__(cls, part: Any, decoy: Any) -> Any:
        kind = type(f"UnusedModel[{type(part).__name__}]", (cls, type(part)), {})
        self = object.__new__(kind)
        object.__getattribute__(self, "__dict__").update(vars(part))  # for the static Protocol lookup only
        object.__setattr__(self, "_part", part)
        object.__setattr__(self, "_decoy", decoy)
        return self

    def __init__(self, part: Any, decoy: Any) -> None:
        del part, decoy  # built in __new__; the part's own __init__ must not run again

    def __getattribute__(self, name: str) -> Any:
        if name == "model":
            return object.__getattribute__(self, "_decoy")
        if name in UnusedModel._OWN:
            return object.__getattribute__(self, name)
        return getattr(object.__getattribute__(self, "_part"), name)

    def __setattr__(self, name: str, value: Any) -> None:
        setattr(object.__getattribute__(self, "_part"), name, value)


__all__ = ["INNER_SEAMS", "TWIN", "DriverSpec", "IgnoringCommands", "UnusedModel", "ignore_step"]
