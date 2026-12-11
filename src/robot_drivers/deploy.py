"""Driver deployments: what the launcher runs is a PINNED commit of each driver, never a dev checkout.

    robot-drivers deploy                       # every registered driver: check origin/main; green moves its pin
    robot-drivers deploy ~/driver_moteus       # one driver
    robot-drivers deploy ~/driver_moteus --sha 1fba9e3   # rollback (or pin any commit), through the same gate
    robot-drivers deploy --list                # name, deployed sha, whether origin/main is ahead ("update available")

Update a driver = land it on its main -> `robot-drivers deploy`. For each driver repo (the dev checkout is only the
source of its git objects): `git fetch origin`, then `robot-drivers check` on origin/main (or `--sha`) in a detached
candidate worktree; green -> `<root>/drivers/<name>` (a detached worktree of that repo, its own `.venv` synced with
`uv sync --frozen`) moves to that sha and `<root>/deployed.json` records it; red -> the previous deployment stays and
the reasons are printed. `<root>` is `~/.local/share/robot-drivers` (`$ROBOT_DRIVERS_DEPLOY_ROOT`).

WHY (2026-12-11, found live by the CANFD session): `robot-drivers launch usb:1209:2323:272813EF` read
/home/bam/driver_moteus's working tree, which a peer had on another branch without the `owner =` line, and refused. Dev
checkouts change under you (peers switch branches), and the runner would execute whatever is checked out; a deployment
changes only through the gate. docs/peps/0006, amendment "deploy".
"""

from __future__ import annotations

import datetime as dt
import json
import os
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

ROOT_ENV = "ROBOT_DRIVERS_DEPLOY_ROOT"
RECORD = "deployed.json"


def root() -> Path:
    return Path(os.environ.get(ROOT_ENV) or Path.home() / ".local" / "share" / "robot-drivers")


@dataclass
class Result:
    name: str
    sha: str
    deployed: bool
    problems: list[str] = field(default_factory=list)
    previous: str | None = None


def _git(cwd: Path, *args: str, check: bool = True) -> str:
    done = subprocess.run(["git", "-C", str(cwd), *args], capture_output=True, text=True, stdin=subprocess.DEVNULL,
                          timeout=300)
    if check and done.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} in {cwd}: {(done.stderr.strip().splitlines() or ['failed'])[-1]}")
    return done.stdout.strip()


def records() -> dict[str, dict]:
    path = root() / RECORD
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, ValueError):
        return {}


def deployed_repos() -> list[Path]:
    """Every deployed driver's pinned worktree, sorted by name (what the launcher reads)."""
    found = []
    for name in sorted(records()):
        path = root() / "drivers" / name
        if (path / "robot-driver.toml").is_file():
            found.append(path)
    return found


# WHY the hardware extra (2026-12-11): a deployment exists to drive the real device, and a driver keeps its vendor SDK
# optional (`driver-realsense[real]` -> pyrealsense2); a plain sync left the D405's owner with "needs pyrealsense2".
# Only these names, not --all-extras: sim / dora extras pull mujoco and dora-rs into every owner.
HARDWARE_EXTRAS = ("real", "hardware")


def hardware_extras(path: Path) -> list[str]:
    """The driver's hardware extras by convention name (`real`, or `hardware`), as declared in its pyproject."""
    import tomllib  # noqa: PLC0415

    try:
        declared = tomllib.loads((Path(path) / "pyproject.toml").read_text(encoding="utf-8"))["project"].get(
            "optional-dependencies", {})
    except (OSError, KeyError, tomllib.TOMLDecodeError):
        return []
    return [name for name in HARDWARE_EXTRAS if name in declared]


def _sync(path: Path) -> None:
    """The deployment's own environment: `uv sync --frozen` from its lock (nothing re-resolved)."""
    if not (path / "pyproject.toml").is_file():
        return
    env = {key: value for key, value in os.environ.items() if key != "VIRTUAL_ENV"}
    extras = [arg for extra in hardware_extras(path) for arg in ("--extra", extra)]
    done = subprocess.run(["uv", "sync", "--frozen", *extras, "--project", str(path)], cwd=path, env=env, capture_output=True,
                          text=True, stdin=subprocess.DEVNULL, timeout=1800)
    if done.returncode != 0:
        raise RuntimeError(f"uv sync --frozen in {path}: {(done.stderr.strip().splitlines() or ['failed'])[-1]}")


def _check(path: Path):
    from robot_drivers import registry  # noqa: PLC0415

    return registry.check(path)


def _verify(path: Path) -> list[str]:
    from robot_drivers import launcher  # noqa: PLC0415

    return launcher.verify_deployment(path)


def verify_all(*, verify=None) -> dict[str, list[str]]:
    """name -> problems for every deployed driver, read in the runner stack as the owner would (moves nothing)."""
    verify = verify or _verify
    return {path.name: list(verify(path)) for path in deployed_repos()}


def deploy(repo: Path, *, sha: str | None = None, checker=None, sync=None, verify=None, fetch: bool = True) -> Result:
    """Check `repo`'s origin/main (or `sha`) in a candidate worktree; green moves the pin, red keeps the previous one."""
    repo = Path(repo).resolve()
    name = repo.name
    checker, sync, verify = checker or _check, sync or _sync, verify or _verify
    if fetch:
        _git(repo, "fetch", "-q", "origin", check=False)  # WHY not fatal: offline, the last fetched origin/main is used
    target = _git(repo, "rev-parse", "--verify", f"{sha or 'origin/main'}^{{commit}}")
    drivers = root() / "drivers"
    drivers.mkdir(parents=True, exist_ok=True)
    previous = records().get(name, {}).get("sha")
    staging = drivers / f".staging-{name}"
    if staging.exists():
        _git(repo, "worktree", "remove", "--force", str(staging), check=False)
    _git(repo, "worktree", "prune")
    _git(repo, "worktree", "add", "-q", "--detach", str(staging), target)
    try:
        result = checker(staging)
        problems = list(result.problems)
    finally:
        _git(repo, "worktree", "remove", "--force", str(staging), check=False)
    if problems:
        return Result(name, target, False, problems, previous)
    final = drivers / name
    if (final / ".git").exists():
        _git(final, "checkout", "-q", "--detach", target)
    else:
        _git(repo, "worktree", "add", "-q", "--detach", str(final), target)
    sync(final)
    # WHY a second gate after the sync (2026-12-11): the repo check imports targets in the driver's own env, but the
    # owner runs them in the runner stack (launcher.compose); only the synced deployment can be imported that way. Red
    # puts the previous pin back, so a deployment never points at code that will not start.
    late = list(verify(final))
    if late:
        if previous and previous != target:
            _git(final, "checkout", "-q", "--detach", previous)
            sync(final)
        elif not previous:
            _git(repo, "worktree", "remove", "--force", str(final), check=False)
        return Result(name, target, False, late, previous)
    data = records()
    data[name] = {"sha": target, "repo": str(repo), "deployed_at": dt.datetime.now(dt.timezone.utc).isoformat(
        timespec="seconds"), "previous": previous}
    (root() / RECORD).write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
    return Result(name, target, True, [], previous)


def status() -> dict[str, dict]:
    """name -> {sha, repo, deployed_at, origin_main, update_available} (origin/main as last fetched; reads only)."""
    rows = {}
    for name, record in records().items():
        repo = Path(record["repo"])
        try:
            head = _git(repo, "rev-parse", "--verify", "origin/main^{commit}")
        except (RuntimeError, OSError, subprocess.SubprocessError):
            head = None
        rows[name] = {**record, "origin_main": head, "update_available": bool(head) and head != record["sha"]}
    return rows


def status_text(rows: dict[str, dict]) -> str:
    if not rows:
        return f"no driver deployed under {root()}: run `robot-drivers deploy`"
    return "\n".join(f"{name}  {row['sha'][:9]}  deployed {row['deployed_at']}"
                     + (f"  update available: origin/main {row['origin_main'][:9]}" if row["update_available"] else "")
                     for name, row in sorted(rows.items()))


__all__ = ["ROOT_ENV", "Result", "deploy", "deployed_repos", "records", "root", "status", "status_text"]
