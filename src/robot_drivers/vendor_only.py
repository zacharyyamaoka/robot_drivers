"""D0, vendor only, on the real device: run a driver's own ``examples/00_vendor_only.py`` (the maker's SDK alone) against
each device that driver claims and that is plugged in now; the rung passes only when every run exits 0.

    ROBOT_DRIVERS_HARDWARE=1 robot-drivers status --run          # or: robot-drivers status --run --hardware

A driver says how its script reaches one device in its robot-driver.toml (decentralized, like its [[driver.match]])::

    [[vendor_only]]                         # top level, beside [[driver]]
    driver = "driver_moteus"                # which [[driver]] (optional when the file declares one)
    script = "examples/00_vendor_only.py"   # the default
    extra = "real"                          # the optional-dependency group holding the vendor SDK (str or list)
    args = ["--fdcanusb", "{tty}"]          # {tty} {video} {serial} {port} {key}: filled from the plugged device
    env = { DRIVER_MOTEUS_REAL = "1" }      # the script's own "yes, real hardware" switch
    shares_device = false                   # true: a second open beside an idle owner is safe (V4L2 nodes)
    timeout_s = 120

WHY opt-in (2026-12-11): the gate also runs in CI, the docs build and sandboxed agent lanes; a D0 that ran whenever a
device happened to be plugged would write camera settings or open a CAN adapter under someone else's run. So D0 runs
only when asked (``ROBOT_DRIVERS_HARDWARE=1`` / ``--hardware``), never inside the no-device sandbox
(``BAM_LANE_NO_DEVICES``), and never on a device another process holds open (an owner: borrow it from its session
first; two openers of one fdcanusb corrupt each other's frames). Otherwise it skips and says why.
WHY by the registry's own match (``devices.best_claim``): the device D0 runs on is the one the driver claims, the same
answer ``robot-drivers match`` and the launcher give.
WHY top level (registry.VENDOR_ONLY_FIELDS): an older robot_drivers' check refuses unknown [[driver]] fields.
"""

from __future__ import annotations

import os
import re
import subprocess
from collections.abc import Callable
from pathlib import Path

from robot_drivers import devices
from robot_drivers.registry import Cell, Declaration

ENV = "ROBOT_DRIVERS_HARDWARE"
SANDBOX_ENV = "BAM_LANE_NO_DEVICES"
DEFAULT_SCRIPT = "examples/00_vendor_only.py"
PLACEHOLDER = re.compile(r"\{(\w+)\}")


def enabled_by_env() -> bool:
    return os.environ.get(ENV, "") not in ("", "0")


def nodes(folder: Path, sysfs_root: str | Path = "/") -> dict[str, str]:
    """The /dev nodes of one USB device folder: ``tty`` (its /dev/serial/by-id link when there is one, else /dev/ttyX)
    and ``video`` (the capture node: the video4linux node whose ``index`` is 0, lowest number first)."""
    folder, root = Path(folder), Path(sysfs_root)
    found: dict[str, str] = {}
    ttys = sorted(path.name for path in folder.glob("*/tty/*"))
    if ttys:
        found["tty"] = f"/dev/{ttys[0]}"
        by_id = root / "dev" / "serial" / "by-id"
        for link in sorted(by_id.glob("*")) if by_id.is_dir() else []:
            if link.is_symlink() and Path(os.readlink(link)).name == ttys[0]:
                found["tty"] = f"/dev/serial/by-id/{link.name}"
                break
    videos = []
    for path in folder.glob("*/video4linux/video*"):
        index = (path / "index").read_text().strip() if (path / "index").is_file() else "0"
        if index == "0":
            videos.append(int(path.name.removeprefix("video")))
    if videos:
        found["video"] = f"/dev/video{min(videos)}"
    return found


def all_nodes(folder: Path) -> list[str]:
    """Every /dev node of the device (tty, video, hidraw, and its usbfs node /dev/bus/usb/BBB/DDD, which libusb SDKs such
    as librealsense open): what an owner may hold."""
    folder = Path(folder)
    names = [path.name for kind in ("tty", "video4linux", "hidraw") for path in folder.glob(f"*/{kind}/*")]
    found = [f"/dev/{name}" for name in sorted(set(names))]
    busnum, devnum = (folder / "busnum"), (folder / "devnum")
    if busnum.is_file() and devnum.is_file():
        found.append(f"/dev/bus/usb/{int(busnum.read_text()):03d}/{int(devnum.read_text()):03d}")
    return found


def open_holders(device_nodes: list[str]) -> dict[str, list[int]]:
    """Which processes hold each node open (/proc/*/fd, like fuser), this one excluded."""
    wanted = {os.path.realpath(node): node for node in device_nodes}
    held: dict[str, list[int]] = {}
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        try:
            fds = list((proc / "fd").iterdir())
        except OSError:
            continue
        for fd in fds:
            try:
                target = os.readlink(fd)
            except OSError:
                continue
            if target in wanted:
                held.setdefault(wanted[target], []).append(int(proc.name))
    return held


def _owner_line(pid: int) -> str:
    try:
        args = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
    except OSError:
        return str(pid)
    return f"{pid} ({args[:120]})"


def claimed_plugged(declaration: Declaration, sysfs_root: str | Path = "/") -> list[tuple[Path, devices.UsbDevice]]:
    """The USB devices plugged in now that this driver claims (the registry's own match)."""
    found = []
    for folder in devices.plugged_usb(sysfs_root):
        device = devices.read_usb(folder)
        if devices.best_claim(declaration.matches, device):
            found.append((folder, device))
    return found


def command(declaration: Declaration, values: dict[str, str], interpreter: list[str] | None) -> list[str]:
    spec = declaration.vendor_only or {}
    script = declaration.repo / spec.get("script", DEFAULT_SCRIPT)
    args = [PLACEHOLDER.sub(lambda m: values[m.group(1)], str(arg)) for arg in spec.get("args", [])]
    if interpreter is None:
        extras = spec.get("extra", [])
        extras = [extras] if isinstance(extras, str) else list(extras)
        # WHY --inexact: the rulers' pytest runs from this same environment; an exact sync for the vendor extra must not
        # pull packages out from under it.
        interpreter = ["uv", "run", "--project", str(declaration.repo), "--frozen", "--inexact",
                       *[flag for extra in extras for flag in ("--extra", extra)], "python"]
    return [*interpreter, str(script), *args]


def cell(declaration: Declaration, *, enabled: bool | None = None, sysfs_root: str | Path = "/",
         interpreter: list[str] | None = None,
         holders: Callable[[list[str]], dict[str, list[int]]] = open_holders) -> Cell:
    """The D0 cell of one driver: pass (every claimed plugged device's run exited 0), fail (any exited non-zero or timed
    out), skip (not asked, sandboxed, nothing plugged, every device held), or not declared (no [[vendor_only]])."""
    spec = declaration.vendor_only
    if spec is None:
        return Cell("not declared", [f"{declaration.name} declares no [[vendor_only]] in robot-driver.toml"])
    if enabled is None:
        enabled = enabled_by_env()
    if not enabled:
        return Cell("skip", [f"D0 opens the real device: opt in with {ENV}=1 (robot-drivers status --run --hardware)"])
    if os.environ.get(SANDBOX_ENV):
        return Cell("skip", [f"D0 needs the device: this run is inside the no-device sandbox ({SANDBOX_ENV})"])
    plugged = claimed_plugged(declaration, sysfs_root)
    if not plugged:
        return Cell("skip", [f"no device {declaration.name} claims is plugged in now"])
    result = Cell("skip")
    for folder, device in plugged:
        label = f"{device.key} ({device.manufacturer} {device.product})".replace("  ", " ")
        held = {node: pids for node, pids in holders(all_nodes(folder)).items() if pids}
        if held and not spec.get("shares_device", False):
            who = "; ".join(f"{node} by {', '.join(_owner_line(pid) for pid in pids)}" for node, pids in held.items())
            result.skipped += 1
            result.reasons.append(f"{label}: held open by {who}: borrow it from its owner first")
            continue
        values = {"serial": device.serial or "", "port": device.port or "", "key": device.key, **nodes(folder, sysfs_root)}
        missing = sorted({m for arg in spec.get("args", []) for m in PLACEHOLDER.findall(str(arg))} - values.keys())
        if missing:
            result.skipped += 1
            result.reasons.append(f"{label}: has no {', '.join(missing)} node for the script's args")
            continue
        argv = command(declaration, values, interpreter)
        env = {**os.environ, **{str(k): str(v) for k, v in spec.get("env", {}).items()}}
        try:
            run = subprocess.run(argv, cwd=declaration.repo, capture_output=True, text=True, check=False, env=env,
                                 timeout=float(spec.get("timeout_s", 120)))
            code, output = run.returncode, (run.stdout + run.stderr).strip()
        except subprocess.TimeoutExpired as error:
            code, output = "timeout", f"no exit after {error.timeout} s"
        tail = " | ".join(output.splitlines()[-6:])[-500:]
        if code == 0:
            result.passed += 1
            result.reasons.append(f"{label}: exit 0: {tail}")
        else:
            result.failed += 1
            result.reasons.insert(0, f"{label}: exit {code}: {tail}")
    result.status = "fail" if result.failed else "pass" if result.passed else "skip"
    return result


__all__ = ["ENV", "all_nodes", "cell", "claimed_plugged", "command", "enabled_by_env", "nodes", "open_holders"]
