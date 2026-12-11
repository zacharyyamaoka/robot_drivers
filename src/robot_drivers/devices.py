"""Which plugged device a driver claims, from its `robot-driver.toml` `[[driver.match]]` entries, and how strongly.

    from robot_drivers import devices
    device = devices.read_usb("/sys/bus/usb/devices/1-3")        # UsbDevice(0x1209, 0x2323, "mjbots", "fdcanusb", ...)
    devices.claim(devices.Match("usb:1209:2323", product="fdcanusb"), device)
    # Claim(strength="strong", how="vid:pid + product string", match=...)

A match is static data, the way a udev rule or a kernel modalias table is: a robot_msgs ``address_key`` pattern (``usb:``,
``can:``, ``eth:``, ``net:``, ``host:`` ... whatever ``DeviceAddress`` supports) plus, for USB, the manufacturer / product
strings the device must also carry (substring, case-insensitive). Matching never imports a driver.

Passive by construction: a device is read from sysfs attribute files only (``idVendor``, ``product``, ...); nothing here
opens a ``/dev`` node, a serial port or a socket.

WHY strings on every USB match (docs/peps/0005): a vid:pid alone is a known hazard here: 0483:5740 is ST's stock Virtual
COM Port and 1209:2323 prints as "bytewerk.org candleLight", and both are fdcanusbs on this machine; mjbots' own udev rule
matches ``ATTRS{product}=="fdcanusb"`` for the same reason.
"""

from __future__ import annotations

import re
import socket
from dataclasses import dataclass, replace
from pathlib import Path

from robot_msgs.control import Usb, matches, parse_address_key

MATCH_FIELDS = ("key", "manufacturer", "product", "contract", "children", "part", "owner", "part_type")
HOSTNAME = "{hostname}"
"""The one placeholder a key may carry: this machine's host name (a computer driver claims the machine it runs on)."""
STRONG, WEAK = "strong", "weak"
ATTRIBUTES = ("idVendor", "idProduct", "manufacturer", "product", "serial", "bcdDevice", "bDeviceClass", "busnum",
              "devpath", "speed", "version")
"""The sysfs attribute files a recorded device keeps: plain read-only text (never ``remove``, ``authorized`` or a binary)."""
PORT_NAME = re.compile(r"^\d+-[\d.]+$")  # "1-3", "3-1.4": a USB device folder, not a root hub (usb1) or an interface (1-3:1.0)
STRANGER_MANUFACTURER, STRANGER_PRODUCT = "Some Other Vendor", "Some Other Device"


@dataclass(frozen=True)
class Match:
    """One ``[[driver.match]]``: a device-key pattern and the USB strings a claimed device must also carry, plus the
    ``contract`` (a ``robot_drivers.CONTRACTS`` key) of the device row it claims and the ``children`` (CONTRACTS keys) an
    owner finds behind it by a scan. The registry fills ``contract`` with the driver's part type when it has exactly one.

    WHY contract and children here (2026-12-11, RobotDx device pages, docs/peps/0007): RobotDx draws a claimed device's
    page from the contract catalog before any owner runs, and names what is behind it ("Behind it: servo, conveyor")."""

    key: str
    manufacturer: str | None = None
    product: str | None = None
    contract: str | None = None
    children: tuple[str, ...] = ()
    part: str | None = None  # "module:callable": (device: DeviceAddress) -> the driver; the default owner wraps it
    owner: str | None = None  # "module:function": (device: DeviceAddress) -> an unstarted lk.Deployment (with children)
    part_type: str | None = None  # the CONTRACTS key `part` answers (default: the driver's one part type)

    @property
    def expanded_key(self) -> str:
        return self.key.replace(HOSTNAME, socket.gethostname() or "computer")

    @property
    def transport(self) -> str:
        return self.key.split(":", 1)[0]

    def as_toml(self) -> str:
        lines = ["[[driver.match]]", f"key = {_quote(self.key)}"]
        lines += [f"{name} = {_quote(value)}" for name in ("manufacturer", "product", "contract")
                  if (value := getattr(self, name))]
        if self.children:
            lines.append("children = [" + ", ".join(_quote(child) for child in self.children) + "]")
        lines += [f"{name} = {_quote(value)}" for name in ("part", "part_type", "owner") if (value := getattr(self, name))]
        return "\n".join(lines) + "\n"


UTILITY_FIELDS = ("name", "title", "summary", "side_effect", "needs_owner", "exclusive", "contract", "module")
_MODULE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)*$")


@dataclass(frozen=True)
class Utility:
    """One ``[[driver.utility]]``: robot_models' ``Utility`` (``name``, ``title``, ``summary``, ``side_effect``) plus

    - ``needs_owner``: False = RobotDx may run it before attaching to the device's owner process;
    - ``exclusive``: True = the device must have NO owner while it runs (a vendor tool, a flash); requires needs_owner False;
    - ``contract``: the CONTRACTS key of the node it targets (None = the match's own contract); a match's ``children`` key
      means it is offered on those child rows;
    - ``module``: required when needs_owner is False: RobotDx runs ``<driver>/.venv/bin/python -I -m <module> --device
      <name> --utility <name> [--node <path>] [--dry-run]``, which prints ONE JSON line (a ``UtilityResult``) and exits
      0 ok, 2 refused, anything else an error.

    The standard names (check_comms, reset, identify) are never declared here: they come from the contract."""

    name: str
    title: str
    summary: str
    side_effect: str
    needs_owner: bool = True
    exclusive: bool = False
    contract: str | None = None
    module: str | None = None


def utility_problems(item) -> list[str]:
    """What is wrong with one ``[[driver.utility]]`` table on its own ([] = fine). WHY robot_models' own Utility as the
    check: the four fields mean exactly what they mean on a Part (snake_case name, SIDE_EFFECTS), not a copy of its rules.
    Whether ``contract`` is a known node and ``module`` imports is the registry's check (it knows the driver)."""

    from robot_models.interfaces.core import STANDARD_TITLES  # noqa: PLC0415
    from robot_models.interfaces.core import Utility as PartUtility  # noqa: PLC0415

    if not isinstance(item, dict):
        return [f"a [[driver.utility]] is not a table: {item!r}"]
    label = item.get("name")
    problems = [f"utility {label!r}: {name} must be a string, got {item.get(name)!r}"
                for name in ("name", "title", "summary", "side_effect") if not isinstance(item.get(name), str)]
    for name in ("needs_owner", "exclusive"):
        if name in item and not isinstance(item[name], bool):
            problems.append(f"utility {label!r}: {name} must be true or false, got {item[name]!r}")
    for name in ("contract", "module"):
        if name in item and (not isinstance(item[name], str) or not item[name].strip()):
            problems.append(f"utility {label!r}: {name} must be a non-empty string, got {item[name]!r}")
    extra = sorted(set(item) - set(UTILITY_FIELDS))
    if extra:
        problems.append(f"utility {label!r} has unknown field(s) {extra} (known: {list(UTILITY_FIELDS)})")
    if problems:
        return problems
    if label in STANDARD_TITLES:
        # WHY (2026-12-11, docs/peps/0007): the contract's catalog already offers check_comms / reset / identify on every
        # row of its type; a TOML copy would be a second, driftable definition of the same thing.
        problems.append(f"utility {label!r} is a standard name: it comes from the contract (robot_drivers/contracts.json), "
                        "never from robot-driver.toml")
    needs_owner, exclusive = item.get("needs_owner", True), item.get("exclusive", False)
    if exclusive and needs_owner:
        problems.append(f"utility {label!r}: exclusive = true means the device must have no owner, so it needs "
                        "needs_owner = false")
    module = item.get("module")
    if not needs_owner and module is None:
        problems.append(f"utility {label!r}: needs_owner = false runs without the owner, so it needs module = "
                        "\"<package>.<module>\" (run as python -I -m <module> --device <name> --utility <name>)")
    if module is not None and not _MODULE.match(module):
        problems.append(f"utility {label!r}: module {module!r} is not a dotted module name")
    try:
        PartUtility(item["name"], item["title"], item["summary"], item["side_effect"])
    except (ValueError, TypeError) as error:
        problems.append(f"utility {label!r}: {error}")
    return problems


TARGET = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)*:[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)*$")


def run_problems(item: dict, known: set[str] | dict, part_types=()) -> list[str]:
    """What is wrong with what one ``[[driver.match]]`` runs (docs/peps/0006, amendment 2026-12-11): a ``usb:`` match
    (a device that plugs in) declares exactly one of ``part`` / ``owner``, any other at most one, each a ``module:callable``; a ``part`` needs one CONTRACTS type (``part_type``, else the
    driver's only part type) so the default owner never asks the part (a camera's settings() opens its SDK)."""
    label = item.get("key")
    part, owner = item.get("part"), item.get("owner")
    problems = []
    if part is None and owner is None:
        if not str(label).startswith("usb:"):
            return []  # WHY optional off USB (PEP 0006 amendment): no plug event starts it; a pi3hat bus or a CPU has none
        return [f"match {label!r}: declares neither part = \"module:callable\" (the driver; the default owner wraps it) "
                "nor owner = \"module:function\" (a Deployment, for a device with children): the launcher has nothing to run"]
    if part is not None and owner is not None:
        problems.append(f"match {label!r}: declares both part = and owner =; give exactly one (owner only for a device "
                        "with children)")
    for name, value in (("part", part), ("owner", owner)):
        if value is not None and (not isinstance(value, str) or not TARGET.match(value)):
            problems.append(f"match {label!r}: {name} {value!r} is not \"package.module:callable\"")
    part_type = item.get("part_type")
    if part_type is not None and owner is not None and part is None:
        problems.append(f"match {label!r}: part_type is for a part = match (an owner = builds its own Deployment)")
    if part is not None:
        types = list(part_types) if isinstance(part_types, (list, tuple)) else []
        chosen = part_type if part_type is not None else (types[0] if len(types) == 1 else None)
        if chosen is None:
            problems.append(f"match {label!r}: part = needs part_type = \"<contract key>\": the driver declares "
                            f"{len(types)} part types ({types}), so the default owner cannot tell which component to build")
        elif not isinstance(chosen, str) or chosen not in known:
            problems.append(f"match {label!r}: part_type {chosen!r} is not a robot_drivers contract ({sorted(known)})")
    return problems


def part_type_of(match: Match, part_types=()) -> str | None:
    """The CONTRACTS key a ``part =`` match's driver answers: its part_type, else the driver's only part type."""
    types = list(part_types)
    return match.part_type or (types[0] if len(types) == 1 else None)


def match_problems(item: dict, known: set[str] | dict) -> list[str]:
    """What is wrong with one ``[[driver.match]]``'s ``contract`` / ``children`` against the ``known`` CONTRACTS keys."""
    label = item.get("key")
    problems = []
    contract = item.get("contract")
    if contract is not None:
        if not isinstance(contract, str):
            problems.append(f"match {label!r}: contract must be a string (a robot_drivers contract key), got {contract!r}")
        elif contract not in known:
            problems.append(f"match {label!r}: contract {contract!r} is not a robot_drivers contract ({sorted(known)})")
    children = item.get("children", [])
    if not isinstance(children, list) or not all(isinstance(child, str) for child in children):
        problems.append(f"match {label!r}: children must be a list of contract keys, got {children!r}")
    else:
        unknown = [child for child in children if child not in known]
        if unknown:
            problems.append(f"match {label!r}: children {unknown} are not robot_drivers contracts ({sorted(known)})")
    return problems


@dataclass(frozen=True)
class UsbDevice:
    """A USB device as sysfs describes it (or a recorded copy of those files)."""

    vendor_id: int
    product_id: int
    manufacturer: str = ""
    product: str = ""
    serial: str | None = None
    port: str | None = None
    source: str = ""

    @property
    def address(self) -> Usb:
        return Usb(self.vendor_id, self.product_id, serial=self.serial or None, port_path=self.port or None)

    @property
    def key(self) -> str:
        return (f"usb:{self.vendor_id:04x}:{self.product_id:04x}" + (f":{self.serial}" if self.serial else "")
                + (f"@{self.port}" if self.port else ""))


@dataclass(frozen=True)
class Claim:
    strength: str  # strong | weak
    how: str  # "vid:pid + product string", "vid:pid only", "CAN bus pattern", ...
    match: Match


def _quote(text: str) -> str:
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


def problems_of(match: Match) -> list[str]:
    """What is wrong with one match on its own ([] = fine): an unreadable key, an empty string, a bare USB id."""

    problems = []
    try:
        parse_address_key(match.expanded_key)
    except (ValueError, TypeError) as error:
        return [f"match {match.key!r} is not a device key: {error}"]
    for name in ("manufacturer", "product"):
        value = getattr(match, name)
        if value is not None and (not isinstance(value, str) or not value.strip()):
            problems.append(f"match {match.key!r}: {name} must be a non-empty string, got {value!r}")
    if match.transport == "usb" and not (match.manufacturer or match.product):
        problems.append(f"match {match.key!r} has no manufacturer or product string: a vid:pid alone claims other "
                        "vendors' devices (0483:5740 is ST's Virtual COM Port, 1209:2323 is candleLight); add the "
                        "device's product = \"...\" (robot-drivers add --from-device reads it)")
    return problems


def claim(match: Match, device) -> Claim | None:
    """How ``match`` claims ``device`` (a ``UsbDevice``, or a robot_msgs ``DeviceAddress`` for any transport), or None."""

    try:
        pattern = parse_address_key(match.expanded_key)
    except (ValueError, TypeError):
        return None  # an unreadable key claims nothing (`check` names it: problems_of)
    address = device.address if isinstance(device, UsbDevice) else device
    if not matches(pattern, address):
        return None
    if not isinstance(pattern, Usb):
        word = {"can": "CAN bus", "eth": "IP device", "net": "interface name", "tty": "serial port path", "host": "computer"}
        return Claim(STRONG, f"{word.get(match.transport, match.transport)} pattern", match)
    strings = []
    for name in ("manufacturer", "product"):
        wanted = getattr(match, name)
        if wanted is None:
            continue
        have = getattr(device, name, "") if isinstance(device, UsbDevice) else ""
        if wanted.lower() not in (have or "").lower():
            return None  # WHY: the driver named the string it wants; the same ids with another string are someone else's
        strings.append(name)
    if strings:
        # WHY one word for both: RobotDx's Developer view says "vid:pid + product string"; the product is what names the device
        return Claim(STRONG, "vid:pid + product string" if "product" in strings else "vid:pid + manufacturer string", match)
    pinned = [name for name, value in (("serial", pattern.serial), ("port", pattern.port_path)) if value is not None]
    if pinned:
        return Claim(STRONG, "vid:pid + " + " + ".join(pinned), match)
    return Claim(WEAK, "vid:pid only" if pattern.product_id is not None else "vendor id only", match)


def best_claim(driver_matches, device) -> Claim | None:
    """The strongest of a driver's claims on ``device`` (strong beats weak; the first match wins a tie)."""

    best = None
    for match in driver_matches:
        found = claim(match, device)
        if found and (best is None or (best.strength == WEAK and found.strength == STRONG)):
            best = found
    return best


def stranger(device: UsbDevice) -> UsbDevice:
    """The same vid:pid as ``device`` with another vendor's strings: what a generic id looks like when it is not ours."""

    return replace(device, manufacturer=STRANGER_MANUFACTURER, product=STRANGER_PRODUCT, serial="STRANGER0", source="stranger")


# ----- sysfs (or a recorded copy of it): read only ------------------------------------------------------------------------
def _read(path: Path) -> str | None:
    try:
        return path.read_text(errors="replace").strip("\x00\n ") or None
    except OSError:
        return None


def is_usb_device(folder: Path) -> bool:
    return (Path(folder) / "idVendor").is_file() and (Path(folder) / "idProduct").is_file()


def read_usb(folder: str | Path) -> UsbDevice:
    """A USB device from its sysfs folder (``/sys/bus/usb/devices/1-3``) or a recorded copy of its attribute files."""

    folder = Path(folder)
    vendor, product = _read(folder / "idVendor"), _read(folder / "idProduct")
    if vendor is None or product is None:
        raise ValueError(f"{folder} holds no idVendor / idProduct: not a USB device")
    port = folder.name if PORT_NAME.match(folder.name) else None
    busnum, devpath = _read(folder / "busnum"), _read(folder / "devpath")
    if port is None and busnum and devpath:
        port = f"{busnum}-{devpath}"
    return UsbDevice(int(vendor, 16), int(product, 16), manufacturer=_read(folder / "manufacturer") or "",
                     product=_read(folder / "product") or "", serial=_read(folder / "serial"), port=port, source=str(folder))


def plugged_usb(sysfs_root: str | Path = "/") -> list[Path]:
    """Every USB device folder plugged in now (not root hubs, interfaces or hubs), sorted by port."""

    base = Path(sysfs_root) / "sys" / "bus" / "usb" / "devices"
    try:
        entries = sorted(base.iterdir())
    except OSError:
        return []
    return [entry for entry in entries if PORT_NAME.match(entry.name) and is_usb_device(entry)
            and _read(entry / "bDeviceClass") != "09"]


def resolve(spec: str, sysfs_root: str | Path = "/") -> tuple[Path | None, str | None]:
    """``(usb device folder, None)`` for a USB port path (``1-3``), a /dev node (``/dev/ttyACM0``, a by-id link), a
    network interface (``can0``) or a sysfs folder; ``(None, "net:<name>")`` for an interface on no USB device."""

    root = Path(sysfs_root)
    sysfs = root / "sys"
    candidate = Path(spec)
    if PORT_NAME.match(spec):
        folder = sysfs / "bus" / "usb" / "devices" / spec
        if is_usb_device(folder):
            return folder, None
        raise ValueError(f"no USB device at port {spec} ({folder})")
    if candidate.is_absolute() and is_usb_device(root / candidate.relative_to("/")) and str(candidate).startswith("/sys/"):
        return root / candidate.relative_to("/"), None
    if candidate.is_absolute() and is_usb_device(candidate):
        return candidate, None
    names = []
    if spec.startswith("/dev/"):
        node = root / spec.lstrip("/")
        names.append((node.resolve() if node.is_symlink() else node).name)
    else:
        names.append(spec)
    for name in names:
        for kind in ("tty", "video4linux", "net", "hidraw", "input"):
            link = sysfs / "class" / kind / name / "device"
            if not link.exists():
                continue
            folder = link.resolve()
            while folder != folder.parent:
                if is_usb_device(folder):
                    return folder, None
                folder = folder.parent
            if kind == "net":
                return None, f"net:{name}"
            raise ValueError(f"{spec} is on no USB device: write its [[driver.match]] by hand")
    raise ValueError(f"{spec}: not a USB port path, a /dev node or a network interface this machine has")


def record(folder: Path, destination: Path) -> list[Path]:
    """Copy ``folder``'s plain attribute files (``ATTRIBUTES``) to ``destination``: the device, replayable without it."""

    destination.mkdir(parents=True, exist_ok=True)
    written = []
    for name in ATTRIBUTES:
        source = Path(folder) / name
        if source.is_file():
            text = _read(source)
            if text is None:
                continue
            target = destination / name
            target.write_text(text + "\n", encoding="utf-8")
            written.append(target)
    return written


def fixture_name(device: UsbDevice) -> str:
    slug = re.sub(r"[^a-z0-9]+", "-", (device.product or f"{device.vendor_id:04x}-{device.product_id:04x}").lower()).strip("-")
    return f"{slug}-{device.port}" if device.port else slug


def recorded(repo: Path) -> list[Path]:
    """The recorded plugged devices a driver repo keeps for its replay (``tests/data/plugged/*/``)."""

    base = Path(repo) / "tests" / "data" / "plugged"
    return sorted(path for path in base.iterdir() if path.is_dir()) if base.is_dir() else []


__all__ = ["TARGET", "part_type_of", "run_problems", "UTILITY_FIELDS", "Utility", "match_problems", "utility_problems", "ATTRIBUTES", "HOSTNAME", "MATCH_FIELDS", "STRONG", "WEAK", "Claim", "Match", "UsbDevice", "best_claim", "claim",
           "fixture_name", "is_usb_device", "plugged_usb", "problems_of", "read_usb", "record", "recorded", "resolve",
           "stranger"]
