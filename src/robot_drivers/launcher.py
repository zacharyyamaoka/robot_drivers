"""The Component Launcher (docs/peps/0006): for a device a driver claims, exactly one owner process runs it, and anyone
who asks learns where to attach. Linux does the watching and the starting (udev + systemd user units); like_keras holds
the name (like_keras.names, CONTRACT §15 A76); the driver provides one function.

    robot-drivers launch usb:0483:5740:272813EF       # attach-or-start; prints the attach address (last stdout line)
    robot-drivers launch <device> --replace           # a deliberate launch takes the name over; the old owner queues
    robot-drivers owners [--json]                     # who owns what (read-only)
    robot-drivers owner <device>                      # run one owner in the foreground (the unit's command)
    robot-drivers install-rules                       # the systemd user templates + the udev rules (prints the sudo line)
    systemctl --user stop lk-owner@<name>             # stop: stock, no verb of ours

    from robot_drivers import launcher
    address = launcher.launch("usb:0483:5740:272813EF")   # "unix:/run/user/1000/like_keras/usb:0483:5740:272813EF.sock"
    arm = lk.attach(address)                               # every client, always: attach only

A driver declares, on the `[[driver.match]]` it serves, ONE of (docs/peps/0006, amendment 2026-12-11):

    part = "driver_realsense:RealSenseCamera.from_device"   # (device: DeviceAddress) -> the driver; the default owner is
                                                           # a one-component Deployment of robot_components.component(part)
    owner = "driver_moteus_owner.launch:deployment"        # (device: DeviceAddress) -> an unstarted lk.Deployment, for a
                                                           # device with children (the fdcanusb: adapter -> boards)

The device's name is its key without the port when it has a serial (`usb:0483:5740:272813EF`), so the same adapter on
another port keeps its address; only a device with no serial keeps the port (`usb:0483:5740@1-3`).

Exit codes of `owner`: 0 stopped or already owned (it then attaches nowhere; the name's owner serves), 10 replaced (only
without a queue; like_keras.names.EXIT_REPLACED), 11 refused (plan() said no; the reason is the last stderr line).
"""

from __future__ import annotations

import argparse
import importlib
import importlib.util
import json
import os
import re
import shlex
import socket
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

EXIT_REPLACED = 10  # = like_keras.names.EXIT_REPLACED (a unit counts it as clean)
EXIT_REFUSED = 11
OWNER_UNIT, PLUG_UNIT = "lk-owner", "lk-plug"
UDEV_FILE = "90-lk-owner.rules"
UDEV_TARGET = Path("/etc/udev/rules.d") / UDEV_FILE
ALIAS_DIR = "/dev/lk"  # SYSTEMD_ALIAS of a claimed device: its device unit is dev-lk-<name>.device
ROOTS_ENV = "ROBOT_DRIVERS_ROOTS"  # where */robot-driver.toml are read (os.pathsep list; default ~)
SYSFS_ENV = "ROBOT_DRIVERS_SYSFS_ROOT"  # a recorded sysfs tree instead of / (tests, the plug-in replay)
READY_TIMEOUT_S = 30.0
UNIT_ENV = "ROBOT_DRIVERS_OWNER_UNIT"  # set by lk-owner@.service to its own name: "started by" in owners and REFUSED


class Refused(RuntimeError):
    """plan() said refuse, or the owner could not be started: the message is the reason."""


# ---------------------------------------------------------------- the pure decision (PEP 0006's table)


@dataclass(frozen=True)
class Claim:
    """robot_drivers registry: which driver's [[driver.match]] fits this device."""

    driver: str
    owner: str  # "module:function": the owner builder, or the part callable (kind "part")
    strong: bool  # vid:pid + a product/manufacturer string (or serial), or a non-USB pattern
    kind: str = "owner"  # "owner" (-> a Deployment) | "part" (-> the driver; the default one-component owner)
    repo: str = ""
    part_type: str | None = None  # kind "part": the CONTRACTS key whose component wraps it


@dataclass(frozen=True)
class Seen:
    """Read-only facts about who has the device now (/proc, the name's lock, the socket)."""

    socket_answers: bool = False
    lock_holder: str | None = None  # "pid 812 lk-owner@...", "pid 4410 fivebar deployment"
    tty_holders: tuple[str, ...] = ()  # openers that hold the port WITHOUT the lock (moteus_tool, old code)


@dataclass(frozen=True)
class Plan:
    action: str  # "attach" | "start" | "refuse"
    why: str


def plan(name: str, claims: list[Claim], seen: Seen, *, replace: bool = False) -> Plan:
    """Attach, start or refuse, and why: PEP 0006's decision, from read-only facts (tests/test_launcher.py's table)."""
    if not claims:
        return Plan("refuse", "no driver claims it (unclaimed device)")
    if len(claims) > 1:
        return Plan("refuse", f"claimed by {len(claims)} drivers: {[c.driver for c in claims]}")
    if not claims[0].strong:
        return Plan("refuse", "vid:pid-only claim: would open someone else's device")
    if not claims[0].owner:
        return Plan("refuse", f"{claims[0].driver} declares no part = or owner = on this match: nothing to run")
    if seen.tty_holders and not seen.lock_holder:
        return Plan("refuse", f"held without the lock by {seen.tty_holders[0]}: no owner can open it safely")
    if seen.socket_answers and not replace:
        return Plan("attach", f"{name} already has an owner ({seen.lock_holder})")
    if seen.lock_holder and replace:
        return Plan("start", f"replace {seen.lock_holder}: it releases, then the new owner takes the name")
    if seen.lock_holder:
        return Plan("attach", f"{seen.lock_holder} is starting; wait for {name} to answer")
    return Plan("start", f"start {claims[0].owner} as {name}")


# ---------------------------------------------------------------- the device and its name


def device_name(device) -> str:
    """The device's owner name: its key without the port when it has a serial, else with it. `device` is a key string,
    a robot_msgs DeviceAddress or a devices.UsbDevice. WHY (PEP 0006): the same adapter moved to another port keeps its
    address; and `:` is valid in a systemd unit instance, so the serial name is the unit instance unescaped."""
    from robot_msgs.control import Usb, address_key, parse_address_key  # noqa: PLC0415

    from robot_drivers import devices  # noqa: PLC0415

    address = device.address if isinstance(device, devices.UsbDevice) else (
        parse_address_key(device) if isinstance(device, str) else device)
    if isinstance(address, Usb) and address.serial:
        address = Usb(address.vendor_id, address.product_id, serial=address.serial, port_path=None)
    name = address_key(address)
    if "/" in name or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.:@-]*", name):
        raise Refused(f"{name!r} cannot be an owner name (a '/' or another character like_keras names refuse): claim the "
                      "device by its USB key instead")
    return name


def _sysfs_root() -> Path:
    return Path(os.environ.get(SYSFS_ENV) or "/")


def resolve(spec: str):
    """(address, usb device or None) for a device key or name, a USB port path (1-3) or a /dev node. A USB key with a
    serial is found among the plugged devices (sysfs, read only), so the owner gets the port it is on now."""
    from robot_msgs.control import Usb, parse_address_key  # noqa: PLC0415

    from robot_drivers import devices  # noqa: PLC0415

    root = _sysfs_root()
    spec = name_of_instance(spec)  # the unit's %I for a no-serial device: usb:<vid>:<pid>:port<bus>_<devpath>
    if ":" not in spec or spec.startswith("/"):
        folder, key = devices.resolve(spec, root)
        if folder is None:
            return parse_address_key(key), None
        usb = devices.read_usb(folder)
        return usb.address, usb
    address = parse_address_key(spec)
    if not isinstance(address, Usb):
        return address, None
    for folder in devices.plugged_usb(root):
        usb = devices.read_usb(folder)
        if (usb.vendor_id, usb.product_id) != (address.vendor_id, address.product_id):
            continue
        if address.serial is not None and usb.serial != address.serial:
            continue
        if address.port_path is not None and usb.port != address.port_path:
            continue
        return usb.address, usb
    raise Refused(f"{spec} is not plugged in (no USB device {address.vendor_id:04x}:{address.product_id or 0:04x}"
                  + (f" with serial {address.serial}" if address.serial else "") + " under /sys/bus/usb/devices)")


def roots() -> list[Path]:
    raw = os.environ.get(ROOTS_ENV)
    return [Path(item) for item in raw.split(os.pathsep) if item] if raw else [Path.home()]


def declarations() -> list:
    """The drivers the launcher may run: the DEPLOYED ones (robot_drivers.deploy: each a pinned commit that passed the
    gate), or, as an explicit development opt-in, the `$ROBOT_DRIVERS_ROOTS` / `--roots` checkouts. Never the dev
    checkouts by default: a peer may have one on any branch, and the runner executes what it reads (PEP 0006, "deploy")."""
    from robot_drivers import deploy, registry  # noqa: PLC0415

    if os.environ.get(ROOTS_ENV):
        return registry.discover(roots())
    repos = deploy.deployed_repos()
    if not repos:
        raise Refused(f"no driver is deployed under {deploy.root()}: land the driver on its main, then run "
                      "`robot-drivers deploy` (or pass --roots to run dev checkouts on purpose)")
    found = []
    for repo in repos:
        try:
            found += registry.load(repo)
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return found


def claims_for(device, declarations) -> list[Claim]:
    """Every driver's best claim on `device` (a UsbDevice or a DeviceAddress), with what it runs."""
    from robot_drivers import devices  # noqa: PLC0415

    found = []
    for declaration in declarations:
        best = devices.best_claim(declaration.matches, device)
        if best is None:
            continue
        match = best.match
        kind = "owner" if match.owner else "part"
        found.append(Claim(declaration.name, match.owner or match.part or "", best.strength == devices.STRONG, kind,
                           str(declaration.repo),
                           devices.part_type_of(match, declaration.part_types) if kind == "part" else None))
    return found


def _socket_dir() -> Path:
    return Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp") / "like_keras"


def address_of(name: str) -> str:
    return f"unix:{_socket_dir() / (name + '.sock')}"


def _answers(name: str, timeout_s: float = 0.5) -> bool:
    path = _socket_dir() / f"{name}.sock"
    if not path.exists():
        return False
    probe = socket.socket(socket.AF_UNIX)
    probe.settimeout(timeout_s)
    try:
        probe.connect(str(path))
        return True
    except OSError:
        return False
    finally:
        probe.close()


def lock_holder(name: str) -> dict | None:
    """Who holds the name's lock: like_keras.names.holder when like_keras is installed, else the kernel's lock table."""
    try:
        from like_keras import names  # noqa: PLC0415

        return names.holder(lock_path=str(_socket_dir() / f"{name}.lock"))
    except ImportError:
        pass
    path = _socket_dir() / f"{name}.lock"
    try:
        stat = path.stat()
    except FileNotFoundError:
        return None
    want = f"{os.major(stat.st_dev):02x}:{os.minor(stat.st_dev):02x}:{stat.st_ino}"
    for line in Path("/proc/locks").read_text().splitlines():
        fields = line.split()
        if "->" not in fields and len(fields) > 5 and fields[1] == "FLOCK" and fields[5] == want:
            try:
                written = json.loads(path.read_text() or "{}")
            except ValueError:
                written = {}
            return {**written, "pid": int(fields[4])}
    return None


def _ttys(usb) -> list[str]:
    """The /dev/tty* nodes of a USB device (its interfaces' tty children in sysfs)."""
    if usb is None or not usb.source:
        return []
    folder = Path(usb.source)
    return sorted({f"/dev/{tty.name}" for tty in folder.glob("*/tty/*")} | {f"/dev/{tty.name}" for tty in folder.glob("*/tty*")
                   if tty.name.startswith("tty") and tty.is_dir() and not (tty / "tty").exists()})


def tty_holders(usb, *, except_pids: set[int] = frozenset()) -> tuple[str, ...]:
    """Processes (this user's: /proc fds are private) holding the device's tty open, other than `except_pids`."""
    nodes = set(_ttys(usb))
    if not nodes:
        return ()
    held = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit() or int(proc.name) in except_pids:
            continue
        try:
            for fd in (proc / "fd").iterdir():
                if os.readlink(fd) in nodes:
                    command = (proc / "cmdline").read_bytes().split(b"\0")[0].decode(errors="replace")
                    held.append(f"pid {proc.name} {Path(command).name}")
                    break
        except OSError:
            continue
    return tuple(held)


def seen(name: str, usb=None) -> Seen:
    holder = lock_holder(name)
    pids = {holder["pid"]} if holder else set()
    who = f"pid {holder['pid']} {holder.get('by') or ''}".strip() if holder else None
    return Seen(socket_answers=_answers(name), lock_holder=who, tty_holders=tty_holders(usb, except_pids=pids))


# ---------------------------------------------------------------- systemd


PORT_INSTANCE = re.compile(r"^(usb:[0-9a-f]{4}:[0-9a-f]{4}):port(\d+)_([0-9.]+)$")
PORT_NAME = re.compile(r"^(usb:[0-9a-f]{4}:[0-9a-f]{4})@(\d+)-([0-9.]+)$")


def name_of_instance(instance: str) -> str:
    """A unit instance back to the device name: `usb:3564:fef4:port1_5.1.1` -> `usb:3564:fef4@1-5.1.1` (a device with no
    serial, named by its port as udev started it); `\\xNN` escapes undone; anything else is its own name."""
    text = bytes(instance, "ascii").decode("unicode_escape") if "\\x" in instance else instance
    found = PORT_INSTANCE.match(text)
    return f"{found.group(1)}@{found.group(2)}-{found.group(3)}" if found else text


def unit_instance(name: str) -> str:
    """The unit instance of a device name. A no-serial USB name `usb:<vid>:<pid>@<bus>-<devpath>` is
    `usb:<vid>:<pid>:port<bus>_<devpath>`: the instance udev builds from `$attr{busnum}` / `$attr{devpath}`. WHY no '@'
    or '-' in it: '@' cannot sit in an instance, '-' becomes '/' in %I and \\x2d in the /dev/lk alias's device unit, so
    the plug's `BindsTo=dev-lk-%i.device` would name another unit. Anything else: systemd-escape ([A-Za-z0-9:_.] stay,
    the rest \\xNN; the serial names need none)."""
    found = PORT_NAME.match(name)
    if found:
        return f"{found.group(1)}:port{found.group(2)}_{found.group(3)}"
    out = []
    for index, char in enumerate(name):
        if char.isascii() and (char.isalnum() or char in ":_" or (char == "." and index)):
            out.append(char)
        else:
            out.append("".join(f"\\x{byte:02x}" for byte in char.encode()))
    return "".join(out)


def unit_of(name: str, template: str = OWNER_UNIT) -> str:
    return f"{template}@{unit_instance(name)}.service"


def _systemctl(*args: str, timeout_s: float = 120.0) -> subprocess.CompletedProcess:
    return subprocess.run(["systemctl", "--user", *args], stdin=subprocess.DEVNULL, capture_output=True, text=True,
                          timeout=timeout_s, check=False)


def _unit_state(unit: str) -> dict:
    done = _systemctl("show", unit, "-p", "ActiveState,SubState,MainPID,Result,LoadState,ExecMainStatus")
    return dict(line.split("=", 1) for line in done.stdout.splitlines() if "=" in line)


def _journal_last(unit: str) -> str:
    done = subprocess.run(["journalctl", "--user", "-u", unit, "-n", "20", "-o", "cat", "--no-pager"],
                          stdin=subprocess.DEVNULL, capture_output=True, text=True, check=False, timeout=10)
    lines = [line for line in done.stdout.splitlines() if line.strip() and not line.startswith(("Started ", "Starting "))]
    return lines[-1] if lines else ""


def _marker(name: str) -> Path:
    return _socket_dir() / f"{name}.replace"


# ---------------------------------------------------------------- the verbs


def launch(device: str, *, replace: bool = False, timeout_s: float = READY_TIMEOUT_S, dry_run: bool = False) -> str:
    """Attach-or-start, idempotent: the attach address of `device`'s owner, starting `lk-owner@<name>` when none runs.
    With replace, a deliberate launch takes the name over (the old owner queues). Raises Refused with the reason.
    `dry_run`: decide only, start nothing, return "<action>: <why>"."""
    address, usb = resolve(device)
    name = device_name(usb or address)
    facts = seen(name, usb)
    decided = plan(name, claims_for(usb or address, declarations()), facts, replace=replace)
    if decided.action == "refuse":
        raise Refused(decided.why)
    if dry_run:
        return f"{decided.action}: {decided.why}"
    if decided.action == "attach":
        return _wait_answer(name, timeout_s, why=decided.why)
    unit = unit_of(name)
    state = _unit_state(unit)
    if state.get("LoadState") == "not-found":
        raise Refused(f"{unit} is not installed: run `robot-drivers install-rules` (writes the systemd user templates)")
    ours = facts.lock_holder and state.get("MainPID") not in (None, "0") and facts.lock_holder.startswith(
        f"pid {state.get('MainPID')} ")
    if replace and ours:
        done = _systemctl("restart", unit)  # WHY: the owner IS our unit: a restart is the stock same-owner hand-off
    else:
        if replace and facts.lock_holder:
            _marker(name).parent.mkdir(parents=True, exist_ok=True)
            _marker(name).write_text(json.dumps({"replace": True, "by": f"robot-drivers launch pid {os.getpid()}"}))
        done = _systemctl("start", unit)
    if done.returncode != 0:
        last = _journal_last(unit) or (done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1]
        raise Refused(f"{unit} did not start: {last}")
    return _wait_answer(name, timeout_s, why=f"{unit} started")


def _wait_answer(name: str, timeout_s: float, *, why: str) -> str:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if _answers(name):
            return address_of(name)
        time.sleep(0.05)
    unit = unit_of(name)
    tail = _journal_last(unit)
    raise Refused(f"{name} did not answer within {timeout_s:g} s ({why})" + (f"; {unit}: {tail}" if tail else ""))


def owners() -> list[dict]:
    """Every claimed plugged device and every owner name: who owns it, or why none, and each driver's deployed sha.
    Read-only (sysfs, /proc, systemd, deployed.json)."""
    from robot_drivers import deploy, devices  # noqa: PLC0415

    try:
        found = declarations()
    except Refused:
        found = []
    rows: dict[str, dict] = {}
    for folder in devices.plugged_usb(_sysfs_root()):
        usb = devices.read_usb(folder)
        claims = claims_for(usb, found)
        if not claims:
            continue
        try:
            name = device_name(usb)
        except Refused:
            continue
        rows[name] = {"name": name, "device": usb.key, "port": usb.port, "drivers": [c.driver for c in claims],
                      "runs": claims[0].owner if len(claims) == 1 else None}
    directory = _socket_dir()
    for lock in sorted(directory.glob("*.lock")) if directory.is_dir() else []:
        name = lock.name[: -len(".lock")]
        if name not in rows and lock_holder(name) is not None:
            rows[name] = {"name": name, "device": None, "port": None, "drivers": [], "runs": None}
    done = _systemctl("list-units", f"{OWNER_UNIT}@*", "--all", "--plain", "--no-legend", "--no-pager")
    units = [line.split()[0] for line in done.stdout.splitlines() if line.strip()]
    for unit in units:
        state = _unit_state(unit)
        name = name_of_instance(unit[len(OWNER_UNIT) + 1: -len(".service")])
        rows.setdefault(name, {"name": name, "device": None, "port": None, "drivers": [], "runs": None})
        rows[name]["unit"] = {"name": unit, **state}
    deployed = deploy.status()
    by_driver = {d.name: Path(d.repo).name for d in found}
    for name, row in rows.items():
        row["deployed"] = {driver: deployed.get(by_driver.get(driver, ""), {}) for driver in row["drivers"]}
        holder = lock_holder(name)
        unit = row.get("unit") or {}
        row["address"] = address_of(name)
        row["answers"] = _answers(name)
        row["pid"] = holder["pid"] if holder else None
        if holder:
            plugged = _unit_state(unit_of(name, PLUG_UNIT)).get("ActiveState") == "active"
            by_unit = str(holder["pid"]) == unit.get("MainPID")
            row["started_by"] = ("plug-in" if plugged else "launch") if by_unit else (holder.get("by") or "by hand")
            row["state"] = "owned"
            row["owner"] = f"pid {holder['pid']} {holder.get('by') or ''}".strip()
        elif unit.get("ActiveState") == "failed" or unit.get("Result") not in (None, "success"):
            row["state"] = "owner failed"
            row["why"] = _journal_last(unit["name"])
        elif row["device"]:
            usb = next((devices.read_usb(f) for f in devices.plugged_usb(_sysfs_root())
                        if devices.read_usb(f).key == row["device"]), None)
            held = tty_holders(usb)
            row["state"] = "held without the lock" if held else "claimed, no owner"
            if held:
                row["why"] = held[0]
        else:
            row["state"] = "no owner"
    return sorted(rows.values(), key=lambda row: row["name"])


def owners_text(rows: list[dict]) -> str:
    if not rows:
        return "no claimed device and no owner name"
    lines = []
    for row in rows:
        what = row.get("owner") or row.get("why") or ""
        lines.append(f"{row['name']}  {row['state']}" + (f" ({row.get('started_by')})" if row.get("started_by") else "")
                     + (f"  {what}" if what else "") + (f"  drivers {row['drivers']}" if row["drivers"] else ""))
    return "\n".join(lines)


# ---------------------------------------------------------------- the owner runner


def driver_paths(repo: Path) -> tuple[list[str], list[str]]:
    """(front, back) of the runner's sys.path for a driver repo: its own source tree goes first; its venv's site-packages
    (the vendor SDKs only it needs: pyrealsense2, the OBSBOT SDK) go behind the runner's own packages."""
    repo = Path(repo)
    front = [str(repo / "src")] if (repo / "src").is_dir() else []
    back = sorted(str(folder) for folder in (repo / ".venv" / "lib").glob("python*/site-packages") if folder.is_dir())
    return front, back


def runner_version_problem(repo: Path) -> str | None:
    """Why the runner cannot load this driver's libraries (a different Python minor: compiled SDKs would not load)."""
    mine = f"python{sys.version_info.major}.{sys.version_info.minor}"
    theirs = sorted(folder.parent.name for folder in (Path(repo) / ".venv" / "lib").glob("python*/site-packages"))
    if theirs and mine not in theirs:
        return (f"{Path(repo).name}'s env is {', '.join(theirs)} but the runner is {mine}: its compiled libraries would "
                f"not load; pin the driver to {mine}")
    return None


def compose(repo: Path) -> None:
    """In the runner process: put the driver on sys.path (front: its code; back: its site-packages, .pth files read)."""
    import site  # noqa: PLC0415

    front, back = driver_paths(repo)
    sys.path[:0] = [folder for folder in front if folder not in sys.path]
    for folder in back:
        site.addsitedir(folder)  # appends: the runner's robot_msgs / robot_models / like_keras win


# WHY these imports in the probe: they are what `serve` and the default wrapper import before the driver's code runs
RUNNER_IMPORTS = ("robot_drivers.launcher", "like_keras", "like_keras.names", "robot_msgs.control")
PART_IMPORTS = ("robot_components", "robot_drivers.switch", "robot_drivers.ideal")


def probe_runner(repo: Path, targets: list[tuple[str, str]], *, python: list[str] | None = None,
                 timeout_s: float = 300) -> dict[str, str]:
    """THE runner gate: ``{what: why}`` for everything that does not import as the owner will run it, i.e. the runner
    interpreter + compose(repo) (behind the no-device sandbox: importing a vendor SDK never reaches hardware). `targets`
    is [(kind, "module:callable")]; a part also needs the default wrapper. {} = it will start."""
    from robot_drivers import registry  # noqa: PLC0415

    problems = {}
    if mismatch := runner_version_problem(repo):
        problems["python"] = mismatch
    modules = list(RUNNER_IMPORTS) + (list(PART_IMPORTS) if any(kind == "part" for kind, _ in targets) else [])
    script = ("import importlib, json, sys\n"
              "from robot_drivers import launcher\n"
              "launcher.compose(sys.argv[1])\n"
              "failed = {}\n"
              "for name in json.loads(sys.argv[2]):\n"
              "    try:\n"
              "        importlib.import_module(name)\n"
              "    except BaseException as error:\n"
              "        failed[name] = f'{type(error).__name__}: {error}'\n"
              "for target in json.loads(sys.argv[3]):\n"
              "    try:\n"
              "        launcher._target(target)\n"
              "    except BaseException as error:\n"
              "        failed[target] = f'{type(error).__name__}: {error}'\n"
              "print(json.dumps(failed))\n")
    command = [*(python or [*registry.NO_DEVICE, sys.executable]), "-I", "-c", script, str(repo), json.dumps(modules),
               json.dumps(sorted({target for _, target in targets}))]
    done = subprocess.run(command, cwd=repo, stdin=subprocess.DEVNULL, capture_output=True, text=True, check=False,
                          env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}, timeout=timeout_s)
    if done.returncode != 0 or not done.stdout.strip():
        problems["runner"] = (done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1]
        return problems
    return {**problems, **json.loads(done.stdout.strip().splitlines()[-1])}


def verify_deployment(path: Path, *, probe=None) -> list[str]:
    """The deployed-env gate for one pinned driver: each part / owner it declares imports in the runner stack."""
    from robot_drivers import devices, registry  # noqa: PLC0415

    targets = sorted({("owner" if m.owner else "part", m.owner or m.part) for d in registry.load(Path(path))
                      for m in d.matches if (m.owner or m.part) and devices.TARGET.match(m.owner or m.part)})
    if not targets:
        return []
    failed = (probe or probe_runner)(Path(path), targets)
    return [f"does not start in the runner stack (robot_drivers' interpreter + the driver): {what}: {why}"
            for what, why in sorted(failed.items())]


def owner(device: str, *, replace: bool = False, queue: bool = True, execute=os.execve) -> int:
    """Run `device`'s owner in the foreground (the unit's command): plan(), then exec the driver's own interpreter on
    `serve`, which takes the name, builds, starts and serves. Returns only when it does not exec (refused, attached)."""
    from robot_drivers import registry  # noqa: PLC0415

    marker = None
    try:
        address, usb = resolve(device)
        name = device_name(usb or address)
        marker = _marker(name)
        if marker.exists():  # a deliberate `launch --replace` asked this start to take the name over
            replace = replace or bool(json.loads(marker.read_text() or "{}").get("replace"))
            marker.unlink(missing_ok=True)
        claims = claims_for(usb or address, declarations())
        decided = plan(name, claims, seen(name, usb), replace=replace)
    except (Refused, ValueError) as error:
        print(f"robot-drivers owner {device}: refused: {error}", file=sys.stderr, flush=True)
        return EXIT_REFUSED
    if decided.action == "refuse":
        print(f"robot-drivers owner {device}: refused: {decided.why}", file=sys.stderr, flush=True)
        return EXIT_REFUSED
    if decided.action == "attach":
        print(f"robot-drivers owner {device}: {decided.why}; not starting a second owner", flush=True)
        return 0
    claim = claims[0]
    repo = Path(claim.repo)
    mismatch = runner_version_problem(repo)
    if mismatch:
        print(f"robot-drivers owner {device}: refused: {mismatch}", file=sys.stderr, flush=True)
        return EXIT_REFUSED
    # WHY the launcher's own interpreter, not the driver's (PEP 0006 amendment "one runner stack"): the runner, the name
    # lock, the default wrapper AND the message/model packages they import (robot_msgs, robot_models, robot_diagnostics,
    # robot_state_machine, like_keras, robot_components) are one version, the one robot_drivers' tests ran. Prepending a
    # few source trees onto the driver's env mixed a new robot_drivers with the driver's older robot_msgs / robot_models
    # (2026-12-11: the D405 and PIXY owners died on ImportError). The driver adds only its code (front) and its own
    # third-party libraries (its venv's site-packages, behind ours): compose().
    python = Path(sys.executable)
    env = dict(os.environ)
    key = (usb.address if usb else address)
    from robot_msgs.control import address_key  # noqa: PLC0415

    argv = [str(python), "-m", "robot_drivers.launcher", "serve", "--name", name, "--device", address_key(key),
            "--target", claim.owner, "--kind", claim.kind, "--driver-repo", str(repo), *(["--part-type", claim.part_type] if claim.part_type else []),
            *(["--replace"] if replace else []),
            *([] if queue else ["--no-queue"])]
    print(f"robot-drivers owner {device}: {decided.why} ({claim.driver}, {python})", flush=True)
    execute(argv[0], argv, env)
    return 0  # only a test's execute returns


def _target(dotted: str):
    module, _, qualname = dotted.partition(":")
    value = importlib.import_module(module)
    for part in qualname.split("."):
        value = getattr(value, part)
    if not callable(value):
        raise TypeError(f"{dotted} is not callable")
    return value


def part_deployment(part, part_type: str, *, hz: float = 50.0):
    """The default owner (PEP 0006 amendment): `part` (a driver) inside robot_components' like_keras component of
    `part_type` (a CONTRACTS key), alone in a Deployment, every port exposed. WHY (Zach, 2026-12-11): "Shouldn't like Keras
    just have one thing it can support all components with?". WHY the type is given, never read from the part:
    component() would otherwise call part.settings(), and a camera's opens its SDK while the owner is only being built.
    WHY robot_components.component, lazily (PEP 0001 amendment 2026-12-11): the wrapping is robot_components' registry;
    robot_drivers stays plain Python and imports like_keras only here, when an owner is built."""
    import like_keras as lk  # noqa: PLC0415
    from robot_components import component  # noqa: PLC0415

    from robot_drivers import CONTRACTS  # noqa: PLC0415

    box = component(part, contract=CONTRACTS[part_type])
    system = lk.System("owner")
    system.add(box, "part")
    ports = [getattr(system.part, port) for port in type(box)._lk_ports]
    system.expose(*ports)
    deployment = lk.Deployment(system)
    deployment.place(system.part, hz=hz)
    return deployment


def _sd_notify(text: str) -> None:
    path = os.environ.get("NOTIFY_SOCKET")
    if not path:
        return
    target = "\0" + path[1:] if path.startswith("@") else path
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
        sock.connect(target)
        sock.sendall(text.encode())


def serve(name: str, device_key: str, target: str, kind: str, *, part_type: str | None = None, replace: bool = False,
          queue: bool = True, driver_repo: str | None = None) -> int:
    """In the driver's env: hold `name` (like_keras.names.own), build from the declared target with the device, serve it,
    tell systemd it is ready; on a replace request hand over and wait in line. Returns own()'s code."""
    from like_keras import names  # noqa: PLC0415
    from robot_msgs.control import parse_address_key  # noqa: PLC0415

    if driver_repo:
        compose(Path(driver_repo))
    address = parse_address_key(device_key)
    function = _target(target)

    def build():
        made = function(address)
        return made if kind == "owner" else part_deployment(made, part_type)

    def ready(attach: str) -> None:
        print(f"ready {attach}", flush=True)
        _sd_notify(f"READY=1\nSTATUS=serving {name} at {attach}\nMAINPID={os.getpid()}")

    # WHY the unit's own variable, not INVOCATION_ID: any process started from a desktop or agent session inherits one
    unit = os.environ.get(UNIT_ENV)
    started_by = f"{unit} ({target})" if unit else f"robot-drivers owner pid {os.getpid()} ({target})"
    try:
        return names.own(name, build, replace=replace, queue=queue, ready=ready, by=started_by)
    except names.NameTaken as taken:
        print(f"{name}: already owned ({taken}); not starting a second owner", flush=True)
        return 0


# ---------------------------------------------------------------- generated rules (PEP 0006: the registry drives udev)


def _glob(text: str) -> str:
    """A case-insensitive udev glob for a substring (the registry matches strings case-insensitively)."""
    out = "".join(f"[{c.lower()}{c.upper()}]" if c.isalpha() else ("\\" + c if c in "*?[]|\"\\" else c) for c in text)
    return f"*{out}*"


def udev_rules(declarations) -> str:
    """The registry's USB matches -> one udev rules file (pure). For each match:

    - **start on plug-in** (a match that runs something, `part =` / `owner =`): the USB device itself (one event per plug)
      on vid:pid AND a case-insensitive glob of each string gets the systemd tag, an alias `/dev/lk/<instance>` (its device
      unit `dev-lk-<instance>.device`) and wants `lk-plug@<instance>.service`, which wants the owner and stops it on
      unplug. `<instance>` is the device name: `usb:<vid>:<pid>:<serial>`, or with no serial (the OBSBOT Tiny 4K)
      `usb:<vid>:<pid>:port<busnum>_<devpath>`, which the runner reads back as `usb:<vid>:<pid>@<bus>-<devpath>`;
    - **node permissions** (every claimed device): its USB device node, its ttys and its video4linux nodes are group
      plugdev, mode 0660. WHY plugdev, not uaccess: a headless user service has no seat; WHY here: the rules must not
      depend on another file (70-fdcanusb.rules gives the fdcanusb's tty 0666 today). A tty is also kept from
      ModemManager's probing (ID_MM_DEVICE_IGNORE), which would write to it.
    """
    lines = ["# Generated by `robot-drivers install-rules` from every driver's robot-driver.toml (robot_drivers PEP 0006).",
             "# Do not edit: change the driver's [[driver.match]] and run install-rules again.",
             "# Per claimed USB device: start its owner on plug-in (by serial, else by port), and plugdev 0660 on its nodes.", ""]
    for declaration in sorted(declarations, key=lambda d: d.name):
        for match in declaration.matches:
            run = match.owner or match.part
            if match.transport != "usb":
                continue
            ids = match.key.split(":")
            if len(ids) < 3 or ids[2] in ("", "*"):
                continue
            vendor, product = ids[1].lower(), ids[2].lower()
            prefix = f"usb:{vendor}:{product}"
            fields = [(field, _glob(value)) for field in ("manufacturer", "product") if (value := getattr(match, field))]
            own = "".join(f', ATTR{{{field}}}=="{glob}"' for field, glob in fields)
            parent = "".join(f', ATTRS{{{field}}}=="{glob}"' for field, glob in fields)
            lines.append(f"# {declaration.name}: {match.key}"
                         + (f" product {match.product!r}" if match.product else "")
                         + (f" manufacturer {match.manufacturer!r}" if match.manufacturer else "")
                         + (f" -> {run}" if run else " (runs nothing: node permissions only)"))
            device = f'SUBSYSTEM=="usb", ENV{{DEVTYPE}}=="usb_device", ATTR{{idVendor}}=="{vendor}", ATTR{{idProduct}}=="{product}"{own}'
            if run:
                for serial, instance in (('"?*"', f"{prefix}:$attr{{serial}}"),
                                         ('""', f"{prefix}:port$attr{{busnum}}_$attr{{devpath}}")):
                    lines.append(f'ACTION=="add", {device}, ATTR{{serial}}=={serial}, TAG+="systemd", '
                                 f'ENV{{SYSTEMD_ALIAS}}+="{ALIAS_DIR}/{instance}", '
                                 f'ENV{{SYSTEMD_USER_WANTS}}+="{PLUG_UNIT}@{instance}.service"')
            lines.append(f'ACTION!="remove", {device}, GROUP="plugdev", MODE="0660"')
            under = f'ATTRS{{idVendor}}=="{vendor}", ATTRS{{idProduct}}=="{product}"{parent}'
            lines.append(f'ACTION!="remove", SUBSYSTEM=="tty", {under}, ENV{{ID_MM_DEVICE_IGNORE}}="1", '
                         'GROUP="plugdev", MODE="0660"')
            lines.append(f'ACTION!="remove", SUBSYSTEM=="video4linux", {under}, GROUP="plugdev", MODE="0660"')
    return "\n".join(lines) + "\n"


def unit_files(python: str | Path) -> dict[str, str]:
    """The two systemd user templates. lk-owner@ runs the owner (started by `launch` or by a plug); lk-plug@ is the plug:
    bound to the device unit, it wants the owner and passes its stop on (unplug -> the owner stops)."""
    owner_unit = f"""# Generated by `robot-drivers install-rules` (robot_drivers PEP 0006). One like_keras owner per device name.
[Unit]
Description=like_keras owner of %I (robot_drivers launcher)
Documentation=https://github.com/zacharyyamaoka/robot_drivers/blob/main/docs/peps/0006-the-component-launcher-is-robot-drivers-registry-driving.md
StartLimitIntervalSec=60
StartLimitBurst=5

[Service]
Type=notify
NotifyAccess=main
Environment={UNIT_ENV}=%n
ExecStart={python} -m robot_drivers.launcher owner %I
Restart=on-failure
RestartSec=2
# 10 = replaced (like_keras.names.EXIT_REPLACED): clean, never restarted. 11 = refused: failed, never restarted.
SuccessExitStatus=10
RestartPreventExitStatus=10 11
TimeoutStartSec=60
TimeoutStopSec=20
"""
    plug_unit = f"""# Generated by `robot-drivers install-rules` (robot_drivers PEP 0006). The plug of device %I: udev wants it.
[Unit]
Description=device %I plugged in (robot_drivers launcher)
BindsTo=dev-lk-%i.device
After=dev-lk-%i.device
Wants={OWNER_UNIT}@%i.service
PropagatesStopTo={OWNER_UNIT}@%i.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/true
"""
    return {f"{OWNER_UNIT}@.service": owner_unit, f"{PLUG_UNIT}@.service": plug_unit}


def install_rules(*, unit_dir: Path | None = None, staged: Path | None = None, python: str | Path | None = None,
                  reload=True) -> tuple[list[Path], Path, str]:
    """Write the user templates (unprivileged) and stage the udev rules; return (written, staged rules, the sudo line).
    WHY a printed sudo line: /etc/udev/rules.d needs root, and sudo asks a person for a password."""
    from robot_drivers import registry  # noqa: PLC0415

    unit_dir = unit_dir or Path.home() / ".config" / "systemd" / "user"
    staged = staged or Path.home() / ".config" / "robot_drivers" / UDEV_FILE
    python = python or sys.executable
    written = []
    unit_dir.mkdir(parents=True, exist_ok=True)
    for file_name, text in unit_files(python).items():
        path = unit_dir / file_name
        if not path.exists() or path.read_text() != text:
            path.write_text(text)
        written.append(path)
    staged.parent.mkdir(parents=True, exist_ok=True)
    staged.write_text(udev_rules(declarations()))
    if reload:
        _systemctl("daemon-reload")
    # WHY the trigger: rules apply at the next event, so already-plugged devices get their node permissions (and alias) now;
    # an owner still starts on a device's FIRST activation only (systemd.device: Wants= of an active device is not acted
    # on), so a device plugged before the rules needs a replug or `robot-drivers launch`
    sudo = (f"sudo install -m 0644 {shlex.quote(str(staged))} {UDEV_TARGET} && sudo udevadm control --reload && sudo udevadm "
            "trigger --subsystem-match=usb --subsystem-match=tty --subsystem-match=video4linux --action=add")
    return written, staged, sudo


# ---------------------------------------------------------------- CLI


def add_commands(sub) -> None:
    """The launcher's verbs on robot-drivers' parser (registry.main)."""
    launcher = sub.add_parser("launch", help="attach-or-start a device's owner; prints its attach address (last line)")
    launcher.add_argument("device", help="a device key or name (usb:0483:5740:272813EF), a port path (1-3) or /dev node")
    launcher.add_argument("--replace", action="store_true", help="take the name over; the current owner waits in line")
    launcher.add_argument("--dry-run", action="store_true", help="say attach / start / refuse and why; start nothing")
    lister = sub.add_parser("owners", help="every claimed device and owner name: who owns it, or why none (read-only)")
    lister.add_argument("--json", action="store_true")
    runner = sub.add_parser("owner", help="run one device's owner in the foreground (the lk-owner@ unit's command)")
    runner.add_argument("device")
    runner.add_argument("--replace", action="store_true")
    runner.add_argument("--no-queue", action="store_true", help="when replaced, exit 10 instead of waiting in line")
    sub.add_parser("install-rules", help="write the systemd user templates; stage the udev rules and print the sudo line")
    deployer = sub.add_parser("deploy", help="check each driver's origin/main; green moves its pinned deployment")
    deployer.add_argument("repos", nargs="*", type=Path, help="driver repos (default: every registered one under ~)")
    deployer.add_argument("--sha", help="pin this commit instead of origin/main (a rollback), through the same gate")
    deployer.add_argument("--list", action="store_true", help="each deployed driver's sha; 'update available'")
    deployer.add_argument("--verify", action="store_true",
                          help="import every deployed driver in the runner stack, as its owner will (exit 1 on red)")
    for parser in (launcher, lister, runner):
        parser.add_argument("--roots", nargs="*", type=Path, default=None,
                            help="development only: read these folders' */robot-driver.toml instead of the deployment")


def run_command(args) -> int:
    if getattr(args, "roots", None):
        os.environ[ROOTS_ENV] = os.pathsep.join(str(path) for path in args.roots)
    if args.command == "deploy":
        from robot_drivers import deploy, registry  # noqa: PLC0415

        if args.list:
            print(deploy.status_text(deploy.status()))
            return 0
        if args.verify:
            found = deploy.verify_all()
            for name, problems in sorted(found.items()):
                print(f"{'FAIL' if problems else 'ok  '} {name}")
                for problem in problems:
                    print(f"  - {problem}")
            return 1 if any(found.values()) else 0
        if args.sha and len(args.repos) != 1:
            print("robot-drivers deploy --sha pins one driver: name its repo", file=sys.stderr)
            return 2
        red = 0
        for repo in args.repos or registry.declared_repos([Path.home()]):
            try:
                result = deploy.deploy(repo, sha=args.sha)
            except (RuntimeError, OSError, subprocess.SubprocessError) as error:
                print(f"FAIL {Path(repo).name}: {error}")
                red += 1
                continue
            if result.deployed:
                moved = "unchanged" if result.previous == result.sha else f"from {(result.previous or 'nothing')[:9]}"
                print(f"DEPLOYED {result.name} {result.sha[:9]} ({moved})")
            else:
                red += 1
                print(f"KEPT {result.name} {(result.previous or 'nothing deployed')[:9]}: {result.sha[:9]} is red")
                for problem in result.problems:
                    print(f"  - {problem}")
        return 1 if red else 0
    if args.command == "launch":
        try:
            print(launch(args.device, replace=args.replace, dry_run=args.dry_run), flush=True)
            return 0
        except (Refused, ValueError) as error:
            print(f"robot-drivers launch {args.device}: refused: {error}", file=sys.stderr)
            return EXIT_REFUSED
    if args.command == "owners":
        rows = owners()
        print(json.dumps(rows, indent=2) if args.json else owners_text(rows))
        return 0
    if args.command == "owner":
        return owner(args.device, replace=args.replace, queue=not args.no_queue)
    written, staged, sudo = install_rules()
    for path in written:
        print(f"wrote {path}")
    text = staged.read_text().splitlines()
    matches = sum(1 for line in text if line.startswith("# ") and ": usb:" in line)
    print(f"staged the udev rules at {staged} ({sum(1 for line in text if line.startswith('ACTION'))} rules for {matches} "
          "claimed USB ids); installing them needs root, run this once yourself:")
    print(sudo)
    return 0


def main(argv: list[str] | None = None) -> int:
    """`python -m robot_drivers.launcher owner|serve ...`: the unit's command, and the in-driver-env step it execs."""
    parser = argparse.ArgumentParser(prog="robot_drivers.launcher")
    sub = parser.add_subparsers(dest="command", required=True)
    add_commands(sub)
    server = sub.add_parser("serve", help=argparse.SUPPRESS)
    server.add_argument("--name", required=True)
    server.add_argument("--device", required=True)
    server.add_argument("--target", required=True)
    server.add_argument("--kind", choices=("owner", "part"), required=True)
    server.add_argument("--part-type", default=None)
    server.add_argument("--replace", action="store_true")
    server.add_argument("--no-queue", action="store_true")
    server.add_argument("--driver-repo", default=None)
    args = parser.parse_args(argv)
    if args.command == "serve":
        return serve(args.name, args.device, args.target, args.kind, part_type=args.part_type, replace=args.replace,
                     queue=not args.no_queue, driver_repo=args.driver_repo)
    return run_command(args)


__all__ = ["EXIT_REFUSED", "EXIT_REPLACED", "Claim", "Plan", "Refused", "Seen", "claims_for", "compose", "declarations", "device_name",
           "driver_paths", "probe_runner", "runner_version_problem", "verify_deployment",
           "name_of_instance", "unit_instance",
           "install_rules", "launch", "owner", "owners", "part_deployment", "plan", "resolve", "serve", "udev_rules",
           "unit_files", "unit_of"]


if __name__ == "__main__":
    raise SystemExit(main())
