"""One runner stack (docs/peps/0006, amendment "one runner stack", 2026-12-11): an owner runs on robot_drivers' own
interpreter, so the runner, like_keras and the message/model packages it imports are the version robot_drivers' tests
ran; the driver contributes only its code (front of sys.path) and its venv's site-packages (behind ours). The gate
(`robot-drivers deploy` / `deploy --verify`) imports exactly that composition, so a driver whose env pins an old
robot_msgs or robot_models goes red before a plug-in, not as an ImportError loop in lk-owner@ (the D405 and the PIXY).

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_runner_stack.py -q
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

from robot_drivers import deploy, launcher

MINE = f"python{sys.version_info.major}.{sys.version_info.minor}"
TOML = """\
schema = "robot-driver/2"

[[driver]]
name = "{name}"
part_types = ["servo"]
rulers = "tests/test_rulers.py"

[[driver.match]]
key = "net:stack0"
owner = "{name}:deployment"
"""


def driver_repo(tmp_path: Path, name: str, source: str, *, python: str = MINE) -> Path:
    """A deployed-looking driver: src/<name>, and a .venv whose site-packages carries an OLD robot_msgs (the shadow)."""
    repo = tmp_path / name
    (repo / "src" / name).mkdir(parents=True)
    (repo / "src" / name / "__init__.py").write_text(source)
    site = repo / ".venv" / "lib" / python / "site-packages"
    for package in ("robot_models", "robot_diagnostics"):  # ancient pins; robot_diagnostics is NOT imported by the runner
        (site / package).mkdir(parents=True)  # before compose(), so only sys.path order keeps it out (the D405 case)
        (site / package / "__init__.py").write_text("OLD_SHADOW = True\n")
    (site / "vendor_sdk.py").write_text("VENDOR = 'only in the driver env'\n")
    (repo / "robot-driver.toml").write_text(TOML.format(name=name))
    return repo


def probe(repo: Path, targets):
    return launcher.probe_runner(repo, targets, python=[sys.executable])  # no sandbox needed: nothing opens a device


def test_the_runner_stack_wins_over_the_drivers_old_pins_and_its_vendor_libraries_still_load(tmp_path):
    repo = driver_repo(tmp_path, "driver_stack", "import vendor_sdk\nimport robot_diagnostics\n"
                                                  "def deployment(device):\n    return vendor_sdk.VENDOR\n")
    script = ("import sys, json\nfrom robot_drivers import launcher\nlauncher.compose(sys.argv[1])\n"
              "import robot_diagnostics, vendor_sdk, driver_stack\n"
              "print(json.dumps([robot_diagnostics.__file__, hasattr(robot_diagnostics, 'OLD_SHADOW'), vendor_sdk.VENDOR]))\n")
    done = subprocess.run([sys.executable, "-I", "-c", script, str(repo)], capture_output=True, text=True, check=True)
    diagnostics_file, shadowed, vendor = json.loads(done.stdout.strip().splitlines()[-1])
    assert not shadowed and str(repo) not in diagnostics_file, "the driver's old robot_diagnostics must not win"
    assert vendor == "only in the driver env"
    assert probe(repo, [("owner", "driver_stack:deployment")]) == {}


def test_a_driver_needing_what_the_runner_stack_lacks_is_red_naming_it(tmp_path):
    repo = driver_repo(tmp_path, "driver_red", "from robot_msgs.control import NoSuchMessage\n"
                                               "def deployment(device):\n    return None\n")
    failed = probe(repo, [("owner", "driver_red:deployment")])
    assert "NoSuchMessage" in failed["driver_red:deployment"], failed


def test_a_part_also_needs_the_default_wrapper_to_import(tmp_path, monkeypatch):
    repo = driver_repo(tmp_path, "driver_part", "def make(device):\n    return None\n")
    monkeypatch.setattr(launcher, "PART_IMPORTS", ("robot_drivers.component", "robot_drivers.no_such_wrapper"))
    failed = probe(repo, [("part", "driver_part:make")])
    assert "robot_drivers.no_such_wrapper" in failed, failed  # mutation: the probe really imports the wrapper
    monkeypatch.undo()
    assert probe(repo, [("part", "driver_part:make")]) == {}


def test_a_driver_env_on_another_python_is_refused_by_the_gate_and_the_runner(tmp_path):
    repo = driver_repo(tmp_path, "driver_old_py", "def deployment(device):\n    return None\n", python="python2.7")
    assert "python2.7" in launcher.runner_version_problem(repo)
    assert "python" in probe(repo, [("owner", "driver_old_py:deployment")])


def test_verify_deployment_reads_the_targets_from_the_pinned_toml(tmp_path):
    repo = driver_repo(tmp_path, "driver_listed", "def deployment(device):\n    return None\n")
    seen = []
    problems = launcher.verify_deployment(repo, probe=lambda path, targets: seen.append(targets) or {"x": "boom"})
    assert seen == [[("owner", "driver_listed:deployment")]]
    assert problems and "boom" in problems[0]


def test_lk_runs_the_device_on_the_runner_interpreter_with_the_driver_composed(tmp_path, monkeypatch):
    """What `lk start` runs: robot_drivers' own python (Target.python), and build() composes the pinned repo in the
    `lk run` process before it imports the driver; no PYTHONPATH mixing (Target.env carries only robot_drivers' roots)."""
    import pytest

    pytest.importorskip("like_keras.lifecycle")
    repo = driver_repo(tmp_path, "driver_exec", "import vendor_sdk\ndef deployment(device):\n    return vendor_sdk.VENDOR\n")
    monkeypatch.setenv(launcher.ROOTS_ENV, str(tmp_path))
    monkeypatch.delenv("PYTHONPATH", raising=False)
    found = launcher.target("net:stack0")
    assert found.python == sys.executable
    assert "PYTHONPATH" not in found.env and found.env[launcher.ROOTS_ENV] == str(tmp_path)
    monkeypatch.setattr(sys, "path", list(sys.path))
    assert found.build() == "only in the driver env", "build() composed the driver's src and its site-packages"
    assert sys.path.index(str(repo / "src")) < sys.path.index(next(p for p in sys.path if "site-packages" in p))
