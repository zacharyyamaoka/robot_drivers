"""A device as a like_keras target (docs/peps/0006, amendment "superseded"): robot_drivers resolves a device key to
what `lk run` builds; like_keras owns the lifecycle (`lk run / start / stop / status`, CONTRACT §15 A79).

    lk start usb:8086:0b5b:130523071221        # resolve the device -> its driver (the DEPLOYED one) -> run it as a unit
    lk status --json                           # every claimed plugged device and every running name
    lk stop usb:8086:0b5b:130523071221         # end it (a script holding the name too)
    robot-drivers install-rules                # node permissions only (plugdev 0660); prints the sudo line

The resolver is registered on the entry point group `like_keras.targets` (pyproject.toml) as `target` below: for a
device key, a port path (1-3) or a /dev node it finds the ONE driver that strongly claims the device among the deployed
drivers (robot_drivers.deploy; `$ROBOT_DRIVERS_ROOTS` for dev checkouts on purpose), and returns a like_keras Target:
the name (the device key without the port when it has a serial), a build function that composes the runner stack
(the driver's src in front of sys.path, its venv's site-packages behind) and calls the driver's `owner =` builder, or
wraps its `part =` in the default one-component Deployment, and the processes that hold the device WITHOUT the name.

A driver declares, on the `[[driver.match]]` it serves, ONE of:

    part = "driver_realsense:RealSenseCamera.from_device"   # (device: DeviceAddress) -> the driver; the default
                                                           # deployment is robot_components.component(part) alone
    owner = "driver_moteus_owner.launch:deployment"        # (device: DeviceAddress) -> an unstarted lk.Deployment, for a
                                                           # device with children (the fdcanusb: adapter -> boards)
                                                           # (follow-up: rename the key to `deployment =`)

v1 (Zach, 2026-12-11): no transfer, no auto-start, no queue. "I almost just imagine like you have a button in robotdx to
start/stop component... so if its not running then you get start/stop if it is running you get attach/detach."
"""

from __future__ import annotations

import argparse
import importlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

UDEV_FILE = "90-lk-owner.rules"  # WHY the old file name: installing the new one replaces the auto-start rules in place
UDEV_TARGET = Path("/etc/udev/rules.d") / UDEV_FILE
ROOTS_ENV = "ROBOT_DRIVERS_ROOTS"  # where */robot-driver.toml are read (os.pathsep list); unset: the deployed drivers
SYSFS_ENV = "ROBOT_DRIVERS_SYSFS_ROOT"  # a recorded sysfs tree instead of / (tests, the plug-in replay)
PASSED_ENV = (ROOTS_ENV, SYSFS_ENV, "ROBOT_DRIVERS_DEPLOY_ROOT")  # what `lk start` hands on to the unit it starts
DEVICE_TEXT = re.compile(r"^(usb|net|tty|can|pci|spi|i2c):|^/dev/|^\d+-[\d.]+$")


class Refused(RuntimeError):
    """The device cannot be run: the message is the reason."""


@dataclass(frozen=True)
class Claim:
    """robot_drivers registry: which driver's [[driver.match]] fits this device."""

    driver: str
    owner: str  # "module:function": the owner builder, or the part callable (kind "part")
    strong: bool  # vid:pid + a product/manufacturer string (or serial), or a non-USB pattern
    kind: str = "owner"  # "owner" (-> a Deployment) | "part" (-> the driver; the default one-component owner)
    repo: str = ""
    part_type: str | None = None  # kind "part": the CONTRACTS key whose component wraps it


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
        raise Refused(f"{name!r} cannot be a like_keras name (a '/' or another character names refuse): claim the "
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


PORT_INSTANCE = re.compile(r"^(usb:[0-9a-f]{4}:[0-9a-f]{4}):port(\d+)_([0-9.]+)$")


def name_of_instance(instance: str) -> str:
    """A unit instance back to the device name: `usb:3564:fef4:port1_5.1.1` -> `usb:3564:fef4@1-5.1.1` (a device with no
    serial, named by its port as udev started it); `\\xNN` escapes undone; anything else is its own name."""
    text = bytes(instance, "ascii").decode("unicode_escape") if "\\x" in instance else instance
    found = PORT_INSTANCE.match(text)
    return f"{found.group(1)}@{found.group(2)}-{found.group(3)}" if found else text


def claim_problem(claims: list[Claim]) -> str | None:
    """Why none of `claims` can be run, or None: exactly one strong claim that names what to run."""
    if not claims:
        return "no driver claims it (unclaimed device)"
    if len(claims) > 1:
        return f"claimed by {len(claims)} drivers: {[c.driver for c in claims]}"
    if not claims[0].strong:
        return "vid:pid-only claim: would open someone else's device"
    if not claims[0].owner:
        return f"{claims[0].driver} declares no part = or owner = on this match: nothing to run"
    return None


def _usb_folder(usb) -> Path | None:
    return Path(usb.source) if usb is not None and getattr(usb, "source", None) else None


def holders(usb) -> list[tuple[int, str]]:
    """Processes (this user's) holding any of the device's nodes open: tty, video, hidraw, its usbfs node."""
    from robot_drivers import vendor_only  # noqa: PLC0415

    folder = _usb_folder(usb)
    if folder is None:
        return []
    found = []
    for pids in vendor_only.open_holders(vendor_only.all_nodes(folder)).values():
        for pid in pids:
            try:
                command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")[0].decode(errors="replace")
            except OSError:
                command = "?"
            found.append((pid, Path(command).name))
    return sorted(set(found))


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


# WHY these imports in the probe: they are what `lk run` and the default wrapper import before the driver's code runs
RUNNER_IMPORTS = ("robot_drivers.launcher", "like_keras", "like_keras.names", "like_keras.lifecycle", "robot_msgs.control")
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
    WHY robot_components.component, lazily (PEP 0002 amendment 2026-12-11): the wrapping is robot_components' registry;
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


def target(text: str):
    """The like_keras resolver (entry point `like_keras.targets`): a device -> a like_keras Target, None for text that
    is not a device, like_keras.lifecycle.Refused with the reason when the device cannot be run."""
    if not DEVICE_TEXT.search(text):
        return None
    from like_keras.lifecycle import Refused as NotRunnable, Target  # noqa: PLC0415
    from robot_msgs.control import address_key, parse_address_key  # noqa: PLC0415

    try:
        address, usb = resolve(text)
        name = device_name(usb or address)
        claims = claims_for(usb or address, declarations())
    except (Refused, ValueError) as error:
        raise NotRunnable(str(error)) from None
    problem = claim_problem(claims) or runner_version_problem(Path(claims[0].repo))
    if problem:
        raise NotRunnable(f"{name}: {problem}")
    claim = claims[0]
    key = address_key(usb.address if usb else address)

    def build():
        compose(Path(claim.repo))
        made = _target(claim.owner)(parse_address_key(key))
        return made if claim.kind == "owner" else part_deployment(made, claim.part_type)

    def release() -> None:
        """like_keras A95 (`lk run --transport dora`): the launcher built the owner only to plan it; a dora node builds it
        again and must take the device locks, so let go of what the owner module holds for its life (its `HELD`:
        driver_moteus_owner.launch's rack locks). A part's driver holds nothing until it is activated."""
        if claim.kind != "owner":
            return
        held = getattr(sys.modules.get(claim.owner.partition(":")[0]), "HELD", None)
        while held:
            held.pop().close()

    # WHY this interpreter (PEP 0006 amendment "one runner stack"): robot_msgs, robot_models and like_keras are the
    # versions robot_drivers' tests ran; the driver adds only its src (front) and its site-packages (behind)
    extra = {"release": release} if "release" in getattr(Target, "__dataclass_fields__", {}) else {}  # A92 or later
    return Target(name=name, build=build, describe=f"{claim.driver}: {claim.kind} = {claim.owner}",
                  holders=lambda: holders(usb), python=sys.executable,
                  env={key_: os.environ[key_] for key_ in PASSED_ENV if os.environ.get(key_)}, **extra)


def known() -> list[str]:
    """Every plugged USB device some deployed driver claims, by name (what `lk status` lists before anything runs)."""
    from robot_drivers import devices  # noqa: PLC0415

    try:
        found = declarations()
    except Refused:
        return []
    names = []
    for folder in devices.plugged_usb(_sysfs_root()):
        usb = devices.read_usb(folder)
        if claims_for(usb, found):
            try:
                names.append(device_name(usb))
            except Refused:
                continue
    return sorted(set(names))


target.known = known


# ---------------------------------------------------------------- generated rules (permissions only)


def _glob(text: str) -> str:
    """A case-insensitive udev glob for a substring (the registry matches strings case-insensitively)."""
    out = "".join(f"[{c.lower()}{c.upper()}]" if c.isalpha() else ("\\" + c if c in "*?[]|\"\\" else c) for c in text)
    return f"*{out}*"


def udev_rules(declarations) -> str:
    """The registry's USB matches -> one udev rules file of node PERMISSIONS only (pure): for every claimed device, its
    USB device node, its ttys and its video4linux nodes are group plugdev, mode 0660, and a tty is kept from
    ModemManager's probing (ID_MM_DEVICE_IGNORE), which would write to it. WHY plugdev, not uaccess: a headless user
    service has no seat. Nothing starts on plug-in (v1, PEP 0006 amendment "superseded"): `lk start <device>` does."""
    lines = ["# Generated by `robot-drivers install-rules` from every driver's robot-driver.toml (robot_drivers PEP 0006).",
             "# Do not edit: change the driver's [[driver.match]] and run install-rules again.",
             "# Per claimed USB device: plugdev 0660 on its nodes. Nothing starts on plug-in: `lk start <device>`.", ""]
    for declaration in sorted(declarations, key=lambda d: d.name):
        for match in declaration.matches:
            if match.transport != "usb":
                continue
            ids = match.key.split(":")
            if len(ids) < 3 or ids[2] in ("", "*"):
                continue
            vendor, product = ids[1].lower(), ids[2].lower()
            fields = [(field, _glob(value)) for field in ("manufacturer", "product") if (value := getattr(match, field))]
            own = "".join(f', ATTR{{{field}}}=="{glob}"' for field, glob in fields)
            parent = "".join(f', ATTRS{{{field}}}=="{glob}"' for field, glob in fields)
            lines.append(f"# {declaration.name}: {match.key}"
                         + (f" product {match.product!r}" if match.product else "")
                         + (f" manufacturer {match.manufacturer!r}" if match.manufacturer else ""))
            device = f'SUBSYSTEM=="usb", ENV{{DEVTYPE}}=="usb_device", ATTR{{idVendor}}=="{vendor}", ATTR{{idProduct}}=="{product}"{own}'
            lines.append(f'ACTION!="remove", {device}, GROUP="plugdev", MODE="0660"')
            under = f'ATTRS{{idVendor}}=="{vendor}", ATTRS{{idProduct}}=="{product}"{parent}'
            lines.append(f'ACTION!="remove", SUBSYSTEM=="tty", {under}, ENV{{ID_MM_DEVICE_IGNORE}}="1", '
                         'GROUP="plugdev", MODE="0660"')
            lines.append(f'ACTION!="remove", SUBSYSTEM=="video4linux", {under}, GROUP="plugdev", MODE="0660"')
    return "\n".join(lines) + "\n"


def verify_rules(path: Path) -> str | None:
    """`udevadm verify` of the staged file: None when it parses (or this udevadm has no verify), else its complaint."""
    if shutil.which("udevadm") is None:
        return None
    done = subprocess.run(["udevadm", "verify", str(path)], capture_output=True, text=True, check=False,
                          stdin=subprocess.DEVNULL, timeout=60)
    if "Unknown command" in done.stderr or "invalid option" in done.stderr:
        return None
    return None if done.returncode == 0 else (done.stdout + done.stderr).strip()


def install_rules(*, staged: Path | None = None) -> tuple[Path, str]:
    """Stage the udev rules (unprivileged) and return (staged file, the sudo line). WHY a printed sudo line:
    /etc/udev/rules.d needs root, and sudo asks a person for a password."""
    staged = staged or Path.home() / ".config" / "robot_drivers" / UDEV_FILE
    staged.parent.mkdir(parents=True, exist_ok=True)
    staged.write_text(udev_rules(declarations()))
    problem = verify_rules(staged)
    if problem:
        raise Refused(f"udevadm verify {staged}: {problem}")
    # WHY the trigger: rules apply at the next event, so already-plugged devices get their node permissions now
    sudo = (f"sudo install -m 0644 {shlex.quote(str(staged))} {UDEV_TARGET} && sudo udevadm control --reload && sudo udevadm "
            "trigger --subsystem-match=usb --subsystem-match=tty --subsystem-match=video4linux --action=add")
    return staged, sudo


# ---------------------------------------------------------------- CLI


def add_commands(sub) -> None:
    """install-rules and deploy on robot-drivers' parser (registry.main). Start / stop / status: `lk` (like_keras)."""
    sub.add_parser("install-rules", help="stage the udev rules (node permissions only) and print the sudo line")
    deployer = sub.add_parser("deploy", help="check each driver's origin/main; green moves its pinned deployment")
    deployer.add_argument("repos", nargs="*", type=Path, help="driver repos (default: every registered one under ~)")
    deployer.add_argument("--sha", help="pin this commit instead of origin/main (a rollback), through the same gate")
    deployer.add_argument("--list", action="store_true", help="each deployed driver's sha; 'update available'")
    deployer.add_argument("--verify", action="store_true",
                          help="import every deployed driver in the runner stack, as `lk run` will (exit 1 on red)")


def run_command(args) -> int:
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
    try:
        staged, sudo = install_rules()
    except Refused as error:
        print(f"robot-drivers install-rules: {error}", file=sys.stderr)
        return 1
    text = staged.read_text().splitlines()
    matches = sum(1 for line in text if line.startswith("# ") and ": usb:" in line)
    print(f"staged the udev rules at {staged} ({sum(1 for line in text if line.startswith('ACTION'))} rules for {matches} "
          "claimed USB ids; udevadm verify passed); installing them needs root, run this once yourself:")
    print(sudo)
    return 0


__all__ = ["Claim", "Refused", "claim_problem", "claims_for", "compose", "declarations", "device_name", "driver_paths",
           "holders", "install_rules", "known", "part_deployment", "probe_runner", "resolve", "runner_version_problem",
           "target", "udev_rules", "verify_deployment"]
