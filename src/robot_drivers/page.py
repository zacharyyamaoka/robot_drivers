"""A part type's page, described as data: what a viewer shows for every part of that type, never how it draws it.

    from robot_drivers import SERVO
    from robot_drivers.page import page_problems

    for section in SERVO.page.sections:              # "State", "Command", "Settings"
        for panel in section.panels:
            print(section.title, type(panel).__name__, panel.title, panel.side_effect)
    page_problems(SERVO)                             # [] : every field the page names exists on SERVO's types
    page_json(SERVO.page, SERVO)                     # the page as JSON ("contract-page/0"), what every viewer draws

WHY data and not drawing (Zach, 2026-12-10: "describe the page, don't draw it"): robot_models stays numpy-only, so it
holds no UI library, no Rerun, no web code. Each viewer (RobotDx's web page, a Rerun blueprint, a Foxglove layout) turns
this one description into its own form. See docs/peps/0007-page-described-as-data.md.

Who owns what:

- what data exists: the driver, through the contract's message types (state, command, settings);
- what the page looks like: the contract, once per type (`SERVO.page`), so every servo gets the same page;
- how parts nest (computer -> GPU, computer -> USB -> fdcanusb -> CAN -> board): RobotDx's connection tree, from discovery.
  A page never models it: a page shows ONE part, and a computer's GPU is a part with its own page (Zach, 2026-12-10; the
  `Children` sub-page panel was dropped that day, docs/peps/0010). A page may *link* across to the kinematic tree (`Link`:
  "this servo is joint 2"), never merge the two.

A panel names fields by dotted path on one of the contract's message types (`source`): ``"state"`` is the type `read()`
returns, ``"command"`` the type `command()` takes, ``"settings"`` the settings type. WHY message fields and never
calls like `read()` or `configure()`: a viewer binds a recorded message as easily as a live part, and the fields are
what a recorder stores. `page_problems` checks every named field exists: a missing one is a problem, never a silent pass.

Panel kinds, each carrying RobotDx's side-effect class (`core.SIDE_EFFECTS`):

| panel | shows | side_effect |
|---|---|---|
| `Values` | a table of the fields' current values | query |
| `Plot` | a time series of numeric fields, each with its unit | query |
| `Stream` | an image, depth image or spectral cube field | query |
| `Link` | a field whose value names a node of the kinematic tree | query |
| `SettingsForm` | a form over the settings type (all its fields, or those named) | changes |
| `CommandForm` | a form over the command type (all its fields, or those named) | moves |
| `Custom` | a panel a part's own viewer plugin draws (the OBSBOT gimbal pad) | its own |

Units are the stored value's unit (SI, plus robot_msgs' conventions: degC, %). A viewer converts at its display edge
(angles to degrees for Zach), never in the data.
"""

from __future__ import annotations

import dataclasses
import math
import types
import typing
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np

from robot_models.interfaces.core import SIDE_EFFECTS

if TYPE_CHECKING:
    from robot_models.interfaces.core import Contract

SOURCES = ("state", "command", "settings")
"""Which of the contract's message types a panel reads: `read_type`, `command_type`, `settings_type`."""

STREAM_SHOWS = ("image", "depth", "spectral")
"""How a `Stream` is shown: a colour or mono image, a depth image, a spectral cube."""

LINK_TARGETS = ("joint",)
"""What a `Link` field's value names in the kinematic tree. Only joints so far."""


@dataclass(frozen=True)
class Field:
    """One field a panel shows: its dotted `path` on the panel's message type (``"clock.offset"``), the `unit` its value is
    stored in (``"rad"``, ``"degC"``, ``"%"``, ``"B"``; empty for text and counts) and the `label` a person reads (the
    last path part when left out)."""

    path: str
    unit: str = ""
    label: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.path, str):
            raise TypeError(f"Field.path is a dotted str, got {type(self.path).__name__}")
        if not self.label:
            object.__setattr__(self, "label", self.path.rsplit(".", 1)[-1].replace("_", " ") or "value")


def _fields(owner: str, values: Any) -> tuple[Field, ...]:
    if isinstance(values, (str, Field)):
        raise TypeError(f"{owner}.fields is a tuple of fields, got one {values!r} (write ({values!r},))")
    return tuple(value if isinstance(value, Field) else Field(value) for value in values)


@dataclass(frozen=True, kw_only=True)
class Panel:
    """What every panel shares: a `title`, the message type it reads (`source`) and its `side_effect`."""

    title: str
    source: str = "state"
    side_effect: str = "query"

    def __post_init__(self) -> None:
        if not self.title.strip():
            raise ValueError(f"a {type(self).__name__} needs a title")
        if self.source not in SOURCES:
            raise ValueError(f"{type(self).__name__} {self.title!r}: source {self.source!r} is not one of {SOURCES}")
        if self.side_effect not in SIDE_EFFECTS:
            raise ValueError(f"{type(self).__name__} {self.title!r}: side effect {self.side_effect!r} "
                             f"is not one of {SIDE_EFFECTS}")

    def _view_only(self) -> None:
        if self.side_effect != "query":
            raise ValueError(f"{type(self).__name__} {self.title!r} only shows data: its side effect is 'query'")


@dataclass(frozen=True, kw_only=True)
class Values(Panel):
    """A table of `fields`' current values."""

    fields: tuple[Field, ...]

    def __post_init__(self) -> None:
        super().__post_init__()
        self._view_only()
        object.__setattr__(self, "fields", _fields("Values", self.fields))
        if not self.fields:
            raise ValueError(f"Values {self.title!r} names no field")


@dataclass(frozen=True, kw_only=True)
class Plot(Panel):
    """A time series of numeric `fields` on one chart; each field has a unit. An array field is one line per element
    (per core, per joint)."""

    fields: tuple[Field, ...]

    def __post_init__(self) -> None:
        super().__post_init__()
        self._view_only()
        object.__setattr__(self, "fields", _fields("Plot", self.fields))
        if not self.fields:
            raise ValueError(f"Plot {self.title!r} names no field")
        unitless = [f.path for f in self.fields if not f.unit]
        if unitless:
            raise ValueError(f"Plot {self.title!r}: every plotted field needs a unit, {unitless} have none")


@dataclass(frozen=True, kw_only=True)
class Stream(Panel):
    """An image stream: the robot_msgs `Image` (or `SpectralFrame`) at `field` (``""``: the state itself), shown as
    `show` (one of `STREAM_SHOWS`)."""

    field: str = ""
    show: str = "image"

    def __post_init__(self) -> None:
        super().__post_init__()
        self._view_only()
        if self.show not in STREAM_SHOWS:
            raise ValueError(f"Stream {self.title!r}: show {self.show!r} is not one of {STREAM_SHOWS}")


@dataclass(frozen=True, kw_only=True)
class Link(Panel):
    """A link across to the kinematic tree: `field`'s value (a str, or a tuple of them) names a node of kind `to`
    (``"joint"``). A viewer shows it as "CAN 11 = joint 2" and jumps there; the two trees stay apart."""

    field: str
    to: str = "joint"

    def __post_init__(self) -> None:
        super().__post_init__()
        self._view_only()
        if self.to not in LINK_TARGETS:
            raise ValueError(f"Link {self.title!r}: to {self.to!r} is not one of {LINK_TARGETS}")


@dataclass(frozen=True, kw_only=True)
class SettingsForm(Panel):
    """A form over the settings type: every field when `fields` is empty, else those. Applying it is a `configure`."""

    source: str = "settings"
    side_effect: str = "changes"
    fields: tuple[Field, ...] = ()

    def __post_init__(self) -> None:
        super().__post_init__()
        object.__setattr__(self, "fields", _fields("SettingsForm", self.fields))
        if self.source != "settings":
            raise ValueError(f"SettingsForm {self.title!r} reads the settings type, not {self.source!r}")


@dataclass(frozen=True, kw_only=True)
class CommandForm(Panel):
    """A form over the command type, generated from it: every field when `fields` is empty, else those. Sending it is a
    `command`. A part type may add a richer panel beside it (`Custom`), never in its place."""

    source: str = "command"
    side_effect: str = "moves"
    fields: tuple[Field, ...] = ()

    def __post_init__(self) -> None:
        super().__post_init__()
        object.__setattr__(self, "fields", _fields("CommandForm", self.fields))
        if self.source != "command":
            raise ValueError(f"CommandForm {self.title!r} reads the command type, not {self.source!r}")


@dataclass(frozen=True, kw_only=True)
class Custom(Panel):
    """A panel a part's own viewer plugin draws, named `plugin` (``"obsbot.gimbal_pad"``). A viewer without the plugin
    skips it; the standard panels still show. Added by a part with `Page.add`, never by a contract."""

    plugin: str

    def __post_init__(self) -> None:
        super().__post_init__()
        if not self.plugin.strip():
            raise ValueError(f"Custom {self.title!r} needs the plugin that draws it")


@dataclass(frozen=True)
class Section:
    """A group of panels a viewer shows together (a RobotDx tab, a Rerun container)."""

    title: str
    panels: tuple[Panel, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "panels", tuple(self.panels))
        if not self.title.strip():
            raise ValueError("a Section needs a title")
        bad = [p for p in self.panels if not isinstance(p, Panel)]
        if bad:
            raise TypeError(f"Section {self.title!r} holds panels only, got {[type(p).__name__ for p in bad]}")
        titles = [p.title for p in self.panels]
        repeated = sorted({t for t in titles if titles.count(t) > 1})
        if repeated:
            raise ValueError(f"Section {self.title!r}: panel titles repeat: {repeated}")


@dataclass(frozen=True)
class Page:
    """One part type's page: its `sections`, in order."""

    title: str
    sections: tuple[Section, ...] = field(default=())

    def __post_init__(self) -> None:
        object.__setattr__(self, "sections", tuple(self.sections))
        titles = [s.title for s in self.sections]
        repeated = sorted({t for t in titles if titles.count(t) > 1})
        if repeated:
            raise ValueError(f"Page {self.title!r}: section titles repeat: {repeated}")

    def add(self, *sections: Section) -> Page:
        """A new page with `sections` after the standard ones. WHY add and never replace (Zach, 2026-12-10): a part's
        custom panel (the OBSBOT gimbal pad) sits on top of its type's page; every camera still shows the camera page."""
        return dataclasses.replace(self, sections=self.sections + tuple(sections))

    def panels(self) -> tuple[Panel, ...]:
        """Every panel, section by section."""
        return tuple(panel for section in self.sections for panel in section.panels)


# ---------------------------------------------------------------------------------------------------- the checker


def _unwrap(annotation: Any) -> Any:
    """`X | None` -> X."""
    if typing.get_origin(annotation) in (typing.Union, types.UnionType):
        kept = [a for a in typing.get_args(annotation) if a is not type(None)]
        if len(kept) == 1:
            return kept[0]
    return annotation


def _item_type(annotation: Any) -> Any | None:
    """X for `tuple[X, ...]`, else None."""
    args = typing.get_args(annotation)
    if typing.get_origin(annotation) is tuple and len(args) == 2 and args[1] is Ellipsis:
        return args[0]
    return None


def resolve(root: type, path: str) -> Any:
    """The type annotation at dotted `path` on the dataclass `root` (``""`` is `root` itself), `X | None` unwrapped.
    Raises KeyError naming the first part that is not a field."""
    current: Any = root
    walked = []
    for part in path.split(".") if path else ():
        if not (isinstance(current, type) and dataclasses.is_dataclass(current)):
            where = ".".join(walked) or root.__name__
            raise KeyError(f"{where} is not a message with fields, so it has no {part!r}")
        hints = typing.get_type_hints(current)
        names = [f.name for f in dataclasses.fields(current)]
        if part not in names:
            raise KeyError(f"{current.__name__} has no field {part!r} (it has {names})")
        current = _unwrap(hints[part])
        walked.append(part)
    return current


def _numeric(annotation: Any) -> bool:
    if annotation is np.ndarray or annotation in (float, int):
        return True
    item = _item_type(annotation)
    return item in (float, int)


def _text(annotation: Any) -> bool:
    return annotation is str or _item_type(annotation) is str


def _stream_type_ok(annotation: Any, show: str) -> bool:
    from robot_msgs.sensor import Image  # noqa: PLC0415

    from robot_drivers.camera import SpectralFrame  # noqa: PLC0415  WHY lazy: camera.py imports this module

    return annotation is (SpectralFrame if show == "spectral" else Image)


def _sources(contract: Contract) -> dict[str, type | None]:
    return {"state": contract.read_type, "command": contract.command_type, "settings": contract.settings_type}


def _page_problems(page: Page, sources: dict[str, type | None], where: str) -> list[str]:
    problems: list[str] = []
    for section in page.sections:
        for panel in section.panels:
            here = f"{where}{section.title} / {panel.title}"
            root = sources.get(panel.source)
            if isinstance(panel, Custom):
                continue  # drawn by the part's own plugin: no field of the contract to bind
            if root is None:
                problems.append(f"{here}: reads the {panel.source} type, and this contract has none")
                continue
            problems += _panel_problems(panel, root, here)
    return problems


def _field_type(root: type, path: str, here: str, problems: list[str]) -> Any | None:
    try:
        return resolve(root, path)
    except KeyError as missing:
        problems.append(f"{here}: field {path!r} on {root.__name__}: {missing.args[0]}")
        return None


def _panel_problems(panel: Panel, root: type, here: str) -> list[str]:
    problems: list[str] = []
    if isinstance(panel, (Values, Plot, SettingsForm, CommandForm)):
        for f in panel.fields:
            found = _field_type(root, f.path, here, problems)
            if found is not None and isinstance(panel, Plot) and not _numeric(found):
                problems.append(f"{here}: plots {f.path!r}, which is {found!r}, not a number or an array of them")
    elif isinstance(panel, Stream):
        found = _field_type(root, panel.field, here, problems)
        if found is not None and not _stream_type_ok(found, panel.show):
            problems.append(f"{here}: streams {panel.field or root.__name__!r} as {panel.show!r}, but it is {found!r}")
    elif isinstance(panel, Link):
        found = _field_type(root, panel.field, here, problems)
        if found is not None and not _text(found):
            problems.append(f"{here}: links {panel.field!r}, which is {found!r}, not a name (str or tuple of str)")
    else:
        problems.append(f"{here}: {type(panel).__name__} is not a panel kind this checker knows")
    return problems


def page_problems(contract: Contract, page: Page | None = None) -> list[str]:
    """Everything wrong with `page` (default: `contract.page`) against `contract`'s message types: each a sentence.
    A contract without a page is a problem too, so an empty list means every named field exists, not "nothing checked"."""
    page = contract.page if page is None else page
    if page is None:
        return [f"{contract.key} has no page"]
    if not isinstance(page, Page):
        return [f"{contract.key}.page is a {type(page).__name__}, not a Page"]
    problems = _page_problems(page, _sources(contract), f"{contract.key}: ")
    if not page.panels():
        problems.append(f"{contract.key}: the page has no panel")
    return problems


def check_page(contract: Contract, page: Page | None = None) -> None:
    """Raise ValueError listing every problem `page_problems` finds."""
    problems = page_problems(contract, page)
    if problems:
        raise ValueError("page does not fit its contract:\n- " + "\n- ".join(problems))


# ---------------------------------------------------------------------------------------------------- the page as JSON
# WHY here, the single encoder (2026-12-11, RobotDx device pages): moved from driver_computer/pages.py (2047ce7), which
# proposed it ("move page_json and plain beside page_problems, so every driver and viewer shares one encoding"). The
# catalog (robot_drivers.catalog -> contracts.json) is built with it, so RobotDx draws a page before any owner runs with
# exactly the JSON a running driver sends. tests/test_catalog.py pins it equal to driver_computer's copy.
#
# The JSON (``"contract-page/0"``): a page is ``{"schema", "title", "sections": [{"title", "panels": [...]}]}``; a panel is
# ``{"kind", "title", "source", "side_effect", ...}`` with ``kind`` one of values, plot, stream, link, settings_form,
# command_form, custom, and its own fields (``fields: [{"path", "unit", "label"}]``, ``field``, ``show``, ``to``,
# ``plugin``). A form with no fields named lists every field of its type, marked ``"generated": true`` (Zach, 2026-12-10:
# "the Command tab is generated from the contract's command type").

PAGE_SCHEMA = "contract-page/0"
KINDS = {Values: "values", Plot: "plot", Stream: "stream", Link: "link", SettingsForm: "settings_form",
         CommandForm: "command_form", Custom: "custom"}
PAYLOAD_ELEMENTS = 4096
"""An array longer than this is a payload (an image, a cube), not a value a page shows: its shape and type stand in."""


def plain(value: Any) -> Any:
    """A robot_msgs message (or any value in one) as plain JSON: dataclass fields to a dict, arrays and tuples to lists,
    numpy scalars to numbers, NaN and inf to None, a payload array (> PAYLOAD_ELEMENTS) to ``{"shape", "dtype"}``."""
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {spec.name: plain(getattr(value, spec.name)) for spec in dataclasses.fields(value)}
    if isinstance(value, np.ndarray):
        if value.size > PAYLOAD_ELEMENTS:
            return {"shape": list(value.shape), "dtype": value.dtype.str}
        return [plain(item) for item in value.tolist()] if value.ndim else plain(value.item())
    if isinstance(value, (bytes, bytearray)):
        return {"bytes": len(value)}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if isinstance(value, Mapping):
        return {str(key): plain(item) for key, item in value.items()}
    if isinstance(value, np.generic):
        return plain(value.item())
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return value


def _type_name(annotation: Any) -> str:
    """A field's type as a form needs it: float, int, bool, str, array, a message's name, or a tuple of one."""
    origin = typing.get_origin(annotation)
    args = [arg for arg in typing.get_args(annotation) if arg is not type(None)]
    if origin in (typing.Union, types.UnionType) and len(args) == 1:
        return _type_name(args[0])
    if origin is tuple:
        return f"tuple[{_type_name(args[0])}]" if args else "tuple"
    if annotation is np.ndarray:
        return "array"
    return getattr(annotation, "__name__", str(annotation))


def type_fields(kind: type | None) -> list[dict]:
    """Every field of a message type as a form row (``header`` left out: a stamp is not something a person sets)."""
    if kind is None or not dataclasses.is_dataclass(kind):
        return []
    hints = typing.get_type_hints(kind)
    return [{"path": spec.name, "unit": "", "label": spec.name.replace("_", " "), "type": _type_name(hints[spec.name])}
            for spec in dataclasses.fields(kind) if spec.name != "header"]


def panel_json(panel: Panel, sources: dict[str, type | None] | None = None) -> dict:
    """One panel as JSON. ``sources`` (the contract's message types by source) lets a form with no fields named list its
    type's."""
    out: dict[str, Any] = {"kind": KINDS[type(panel)], "title": panel.title, "source": panel.source,
                           "side_effect": panel.side_effect}
    if isinstance(panel, (Values, Plot, SettingsForm, CommandForm)):
        out["fields"] = [{"path": item.path, "unit": item.unit, "label": item.label} for item in panel.fields]
        if isinstance(panel, (SettingsForm, CommandForm)) and not panel.fields:
            out["fields"] = type_fields((sources or {}).get(panel.source))
            out["generated"] = True
    if isinstance(panel, Stream):
        out.update(field=panel.field, show=panel.show)
    if isinstance(panel, Link):
        out.update(field=panel.field, to=panel.to)
    if isinstance(panel, Custom):
        out["plugin"] = panel.plugin
    return out


def page_json(page: Page, contract: Contract | None = None, *, sources: dict[str, type | None] | None = None) -> dict:
    """A page as JSON (``contract-page/0``); with ``contract``, forms with no fields named list their type's fields."""
    if sources is None:
        sources = _sources(contract) if contract is not None else {}
    return {"schema": PAGE_SCHEMA, "title": page.title,
            "sections": [{"title": section.title, "panels": [panel_json(panel, sources) for panel in section.panels]}
                         for section in page.sections]}


__all__ = [
    "CommandForm", "Custom", "Field", "KINDS", "LINK_TARGETS", "Link", "PAGE_SCHEMA", "PAYLOAD_ELEMENTS", "Page", "Panel",
    "Plot", "SOURCES", "STREAM_SHOWS", "Section", "SettingsForm", "Stream", "Values", "check_page", "page_json",
    "page_problems", "panel_json", "plain", "resolve", "type_fields",
]
