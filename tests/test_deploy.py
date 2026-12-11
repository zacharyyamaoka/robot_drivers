"""`robot-drivers deploy`: the launcher runs PINNED driver deployments, never dev checkouts (docs/peps/0006, amendment
"deploy"). A driver's origin/main is checked in a detached worktree; green moves its pin
(`<deploy root>/drivers/<name>` at that sha, recorded in deployed.json), red keeps the previous one; the dev checkout's
branch and working tree never matter. Real git repos in tmp_path; the gate's driver-env probes are injected.

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_deploy.py -q
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from robot_drivers import deploy, launcher, registry

TOML = """\
schema = "robot-driver/2"

[[driver]]
name = "driver_pinned"
part_types = ["servo"]
rulers = "tests/test_rulers.py"

[[driver.match]]
key = "net:pinned0"
owner = "driver_pinned:{target}"
"""
SOURCE = "def deployment(device):\n    raise SystemExit('never called by the gate')\n"


def git(cwd: Path, *args: str) -> str:
    return subprocess.run(["git", "-C", str(cwd), *args], capture_output=True, text=True, check=True).stdout.strip()


def commit(repo: Path, target: str, message: str) -> str:
    (repo / "robot-driver.toml").write_text(TOML.format(target=target))
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "--allow-empty", "-m", message)
    return git(repo, "rev-parse", "HEAD")


@pytest.fixture
def driver(tmp_path):
    """A driver repo (the dev checkout) with an origin, one green commit on origin/main."""
    origin = tmp_path / "origin.git"
    subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(origin)], check=True)
    dev = tmp_path / "home" / "driver_pinned"
    dev.mkdir(parents=True)
    git(dev, "init", "-q", "-b", "main")
    git(dev, "config", "user.email", "t@t")
    git(dev, "config", "user.name", "t")
    git(dev, "remote", "add", "origin", str(origin))
    (dev / "tests").mkdir()
    (dev / "tests" / "test_rulers.py").write_text("from robot_drivers.driver_rulers import DriverRulers\n")
    (dev / "src" / "driver_pinned").mkdir(parents=True)
    (dev / "src" / "driver_pinned" / "__init__.py").write_text(SOURCE)
    green = commit(dev, "deployment", "green")
    git(dev, "push", "-q", "origin", "main")
    return dev, green


def checker(repo: Path):
    """The real gate, with the driver-env probes run by this interpreter on the candidate's own src/."""
    return registry.check(repo, roots=[], discovery=lambda r: None,
                          resolver=lambda r, targets: registry.probe_targets([sys.executable], targets,
                                                                             extra_path=[Path(r) / "src"]))


@pytest.fixture
def root(tmp_path, monkeypatch):
    path = tmp_path / "deployed"
    monkeypatch.setenv(deploy.ROOT_ENV, str(path))
    monkeypatch.delenv(launcher.ROOTS_ENV, raising=False)
    return path


def test_a_green_origin_main_is_deployed_and_recorded(driver, root):
    dev, green = driver
    result = deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: [])
    assert result.deployed and result.sha == green, result
    pinned = root / "drivers" / "driver_pinned"
    assert git(pinned, "rev-parse", "HEAD") == green
    record = json.loads((root / "deployed.json").read_text())["driver_pinned"]
    assert record["sha"] == green and record["repo"] == str(dev)
    assert [d.repo for d in launcher.declarations()] == [pinned], "the launcher reads the deployment"


def test_a_red_origin_main_keeps_the_previous_pin(driver, root):
    dev, green = driver
    deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: [])
    red = commit(dev, "missing", "red: the owner does not resolve")
    git(dev, "push", "-q", "origin", "main")
    result = deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: [])
    assert not result.deployed and result.sha == red
    assert any("does not resolve" in problem for problem in result.problems), result.problems
    assert git(root / "drivers" / "driver_pinned", "rev-parse", "HEAD") == green
    assert json.loads((root / "deployed.json").read_text())["driver_pinned"]["sha"] == green
    assert not list((root / "drivers").glob(".staging*")), "the candidate worktree is removed"


def test_the_dev_checkouts_branch_and_working_tree_do_not_matter(driver, root):
    dev, green = driver
    git(dev, "checkout", "-q", "-b", "codex/something-else")
    (dev / "robot-driver.toml").write_text(TOML.format(target="broken_in_the_working_tree"))
    result = deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: [])
    assert result.deployed and result.sha == green
    owner = launcher.declarations()[0].matches[0].owner
    assert owner == "driver_pinned:deployment", "read from the pinned commit, not the dev working tree"


def test_rollback_is_deploy_with_an_older_sha(driver, root):
    dev, green = driver
    newer = commit(dev, "deployment", "green again")
    git(dev, "push", "-q", "origin", "main")
    assert deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: []).sha == newer
    back = deploy.deploy(dev, sha=green, checker=checker, sync=lambda path: None, verify=lambda path: [])
    assert back.deployed and git(root / "drivers" / "driver_pinned", "rev-parse", "HEAD") == green


def test_status_says_when_origin_main_is_ahead(driver, root):
    dev, green = driver
    deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: [])
    assert deploy.status()["driver_pinned"]["update_available"] is False
    commit(dev, "deployment", "newer")
    git(dev, "push", "-q", "origin", "main")
    git(dev, "fetch", "-q", "origin")
    row = deploy.status()["driver_pinned"]
    assert row["sha"] == green and row["update_available"] is True


def test_with_nothing_deployed_the_launcher_refuses_rather_than_read_dev_checkouts(root):
    with pytest.raises(launcher.Refused, match="robot-drivers deploy"):
        launcher.declarations()


def test_a_runner_red_deployment_puts_the_previous_pin_back(driver, root):
    """The second gate (PEP 0006 "one runner stack"): the synced deployment must import in the runner stack."""
    dev, green = driver
    deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: [])
    newer = commit(dev, "deployment", "repo-green but pins an old robot_models")
    git(dev, "push", "-q", "origin", "main")
    result = deploy.deploy(dev, checker=checker, sync=lambda path: None,
                           verify=lambda path: ["ImportError: cannot import name 'SteppedSwitch'"])
    assert not result.deployed and result.sha == newer and "SteppedSwitch" in result.problems[0]
    assert git(root / "drivers" / "driver_pinned", "rev-parse", "HEAD") == green
    assert json.loads((root / "deployed.json").read_text())["driver_pinned"]["sha"] == green


def test_a_runner_red_first_deployment_leaves_nothing_deployed(driver, root):
    dev, _ = driver
    result = deploy.deploy(dev, checker=checker, sync=lambda path: None, verify=lambda path: ["red"])
    assert not result.deployed
    assert not (root / "drivers" / "driver_pinned").exists()
    assert "driver_pinned" not in deploy.records()


def test_a_deployment_syncs_the_drivers_hardware_extra_only(tmp_path):
    (tmp_path / "pyproject.toml").write_text('[project]\nname = "d"\n[project.optional-dependencies]\n'
                                             'real = ["vendor"]\nsim = ["mujoco"]\ndora = ["dora-rs"]\n')
    assert deploy.hardware_extras(tmp_path) == ["real"]
    (tmp_path / "pyproject.toml").write_text('[project]\nname = "d"\n[project.optional-dependencies]\n'
                                             'hardware = ["opencv-python"]\n')
    assert deploy.hardware_extras(tmp_path) == ["hardware"]
    (tmp_path / "pyproject.toml").write_text('[project]\nname = "d"\n')
    assert deploy.hardware_extras(tmp_path) == []
