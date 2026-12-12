"""Record a part's settings session at its outside and replay it on another backend (docs/peps/0008, ruler D2).

What all three drivers repeat (driver_moteus ``replay``, driver_obsbot ``replay``, driver_realsense ``replay``): a
recorded real session is a list of requests, each with the device's reply; the firmware twin answers the same requests
and every reply must match. The verdicts that matter are accept (reads back as set), reject (refused) and clamp (reads
back as something else). This module does that at the part's OUTSIDE (``configure`` / ``settings`` / ``reset``), so a
driver whose twin is behind a robot_models part gets the ruler without writing a format; a driver with its own
lower-level session (moteus' conf lines, realsense's option table) hands its own replay to ``DriverSpec.replay``.

    from robot_drivers import GenericServoDriver, ServoSettings
    from robot_drivers.replay import Exchange, record_session, replay_session

    requests = [Exchange("configure", {"max_effort": 2.0}), Exchange("configure", {"max_effort": 99.0})]
    recorded = record_session(GenericServoDriver("hinge"), requests)          # each with the reply the part gave
    print(replay_session(recorded, GenericServoDriver("hinge")))              # [] : identical

A session file is JSON lines: a header ``{"schema": "robot_models.outside_session/1", ...}`` then one exchange per
line, ``{"op": "configure", "settings": {...}, "reply": {"settings": {...}}}`` or ``... "reply": {"error": "ValueError"}``.
"""

from __future__ import annotations

import json
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from robot_models.interfaces.core import same_value, settings_changes, settings_values

SCHEMA = "robot_models.outside_session/1"
OPERATIONS = ("configure", "settings", "reset")


@dataclass(frozen=True)
class Exchange:
    """One request at the outside and the reply it got: ``{"settings": {name: value}}`` (the full read-back) or
    ``{"error": "<exception type>"}``. ``reply`` is empty on a request not yet run."""

    op: str
    settings: dict[str, Any] | None = None
    reply: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.op not in OPERATIONS:
            raise ValueError(f"op {self.op!r} is not one of {OPERATIONS}")

    def to_dict(self) -> dict[str, Any]:
        row: dict[str, Any] = {"op": self.op}
        if self.settings is not None:
            row["settings"] = self.settings
        row["reply"] = self.reply
        return row

    @classmethod
    def from_dict(cls, row: dict[str, Any]) -> Exchange:
        return cls(row["op"], row.get("settings"), dict(row.get("reply", {})))


@dataclass(frozen=True)
class Mismatch:
    index: int
    exchange: Exchange
    replayed: dict[str, Any]

    @property
    def why(self) -> str:
        return f"#{self.index} {self.exchange.op} {self.exchange.settings or ''}: recorded {self.exchange.reply}; " \
               f"replayed {self.replayed}"

    def __str__(self) -> str:
        return self.why


def run_exchange(part: Any, exchange: Exchange) -> dict[str, Any]:
    """Run one request on ``part`` and return the reply it gives (never raises for a refusal: that IS the reply)."""
    try:
        if exchange.op == "configure":
            back = part.configure(part.settings_type(**(exchange.settings or {})))
        elif exchange.op == "reset":
            part.run("reboot")  # WHY reboot: a recorded "reset" op is the outside restart, named reboot since PEP 0008
            back = part.settings()
        else:
            back = part.settings()
    except (ValueError, TypeError) as refusal:
        return {"error": type(refusal).__name__}
    return {"settings": settings_values(back)}


def record_session(part: Any, requests: Iterable[Exchange]) -> list[Exchange]:
    """Each request run on ``part``, with its reply: the recorder and the replay share ``run_exchange``."""
    return [Exchange(request.op, request.settings, run_exchange(part, request)) for request in requests]


def standard_probe(part: Any) -> list[Exchange]:
    """A session with an accept, a reject and a read-back after each: half the first positive setting, then that
    setting a million times over (no part supports it, so it is refused or clamped), then a reset."""
    current = settings_changes(part.settings())
    name, value = next((n, v) for n, v in current.items()
                       if isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0)
    return [Exchange("settings"), Exchange("configure", {name: value / 2.0}), Exchange("settings"),
            Exchange("configure", {name: value * 1e6}), Exchange("settings"), Exchange("reset"), Exchange("settings")]


def _same_reply(recorded: dict[str, Any], replayed: dict[str, Any]) -> bool:
    if set(recorded) != set(replayed):
        return False
    if "error" in recorded:
        return recorded["error"] == replayed["error"]
    want, got = recorded.get("settings", {}), replayed.get("settings", {})
    return set(want) == set(got) and all(same_value(want[name], got[name]) for name in want)


def replay_session(exchanges: Sequence[Exchange], part: Any) -> list[Mismatch]:
    """Every recorded request run again on ``part``; each reply that differs is a ``Mismatch`` ([] = identical)."""
    mismatches = []
    for index, exchange in enumerate(exchanges):
        replayed = run_exchange(part, exchange)
        if not _same_reply(exchange.reply, replayed):
            mismatches.append(Mismatch(index, exchange, replayed))
    return mismatches


def doctored(exchanges: Sequence[Exchange]) -> list[Exchange]:
    """The session with its first configure's verdict flipped: an accept recorded as a refusal, a refusal (or a clamp)
    recorded as accepted exactly as asked. A replay that passes this proves nothing."""
    out = list(exchanges)
    for index, exchange in enumerate(out):
        if exchange.op != "configure":
            continue
        if "error" in exchange.reply:
            accepted = {**_last_settings(out[:index]), **(exchange.settings or {})}
            out[index] = Exchange("configure", exchange.settings, {"settings": accepted})
        else:
            out[index] = Exchange("configure", exchange.settings, {"error": "ValueError"})
        return out
    raise ValueError("the session has no configure to doctor")


def _last_settings(exchanges: Sequence[Exchange]) -> dict[str, Any]:
    for exchange in reversed(exchanges):
        if "settings" in exchange.reply:
            return dict(exchange.reply["settings"])
    return {}


def write_session(path: str | Path, exchanges: Sequence[Exchange], header: dict[str, Any] | None = None) -> Path:
    path = Path(path)
    rows = [{"schema": SCHEMA, **(header or {})}, *(exchange.to_dict() for exchange in exchanges)]
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    return path


def load_session(path: str | Path) -> tuple[dict[str, Any], list[Exchange]]:
    lines = [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip()]
    if not lines or lines[0].get("schema") != SCHEMA:
        raise ValueError(f"{path}: not a {SCHEMA} session (first line must be its header)")
    return lines[0], [Exchange.from_dict(row) for row in lines[1:]]


__all__ = ["SCHEMA", "Exchange", "Mismatch", "doctored", "load_session", "record_session", "replay_session",
           "run_exchange", "standard_probe", "write_session"]
