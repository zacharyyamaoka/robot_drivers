"""A device as a like_keras target (docs/peps/0006, amendment "superseded"): robot_drivers resolves a device to what
`lk run` builds (the like_keras resolver `robot_drivers.launcher:target`, entry point group `like_keras.targets`), and
like_keras owns the lifecycle (`lk run / start / stop / status`, CONTRACT §15 A79). Here: which claims can run, the
device's name, the gate's `part =` / `owner =` rule with a mutation per way to get it wrong, the default deployment that
never asks the part, and real `lk run / start / stop / status` processes for the fake driver. No device is opened: the
fake driver (tests/fixtures/fake_launcher_driver) claims network-interface names no machine has.

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_launcher.py -q
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import textwrap
import threading
import time
import tomllib
from pathlib import Path

import pytest

from robot_drivers import devices, launcher, registry
from robot_drivers.launcher import Claim, claim_problem

FIXTURES = Path(__file__).resolve().parent / "fixtures"
FAKE = FIXTURES / "fake_launcher_driver"
NAME = "usb:0483:5740:272813EF"
MOTEUS = Claim("driver_moteus", "driver_moteus_owner.launch:deployment", True)
KEYS = {"device", "name", "state", "address", "pid", "unit", "started_by", "why"}


# ----- which claims can run (the refusals of the old plan() table) --------------------------------------------------
@pytest.mark.parametrize(("label", "claims", "why"), [
    ("one strong claim", [MOTEUS], None),
    ("generic ST serial port", [Claim("driver_moteus", "x:y", False)], "vid:pid-only claim: would open someone else's device"),
    ("unclaimed", [], "no driver claims it (unclaimed device)"),
    ("two drivers", [MOTEUS, Claim("driver_other", "a:b", True)], "claimed by 2 drivers: ['driver_moteus', 'driver_other']"),
    ("nothing to run", [Claim("driver_x", "", True)], "driver_x declares no part = or owner = on this match: nothing to run"),
])
def test_exactly_one_strong_claim_that_names_what_to_run(label, claims, why):
    assert claim_problem(claims) == why, label


# ----- the device's name --------------------------------------------------------------------------------------------
def test_the_name_drops_the_port_when_a_serial_names_the_device():
    usb = devices.UsbDevice(0x0483, 0x5740, "mjbots", "fdcanusb", serial="272813EF", port="1-3")
    assert launcher.device_name(usb) == NAME
    assert launcher.device_name("usb:0483:5740:272813EF@1-7") == NAME  # moved to another port: the same name
    assert launcher.device_name("usb:0483:5740@1-3") == "usb:0483:5740@1-3"  # no serial: the port is its identity
    assert launcher.device_name("net:lkfake0") == "net:lkfake0"
    with pytest.raises(launcher.Refused, match="cannot be a like_keras name"):
        launcher.device_name("tty:/dev/ttyACM0")


# ----- the like_keras resolver --------------------------------------------------------------------------------------
def test_the_resolver_is_registered_on_like_keras_targets():
    project = tomllib.loads((Path(__file__).resolve().parents[1] / "pyproject.toml").read_text())
    assert project["project"]["entry-points"]["like_keras.targets"] == {"robot_drivers": "robot_drivers.launcher:target"}


def test_the_resolver_leaves_non_devices_alone_and_refuses_an_unclaimed_device(monkeypatch):
    lifecycle = pytest.importorskip("like_keras.lifecycle")
    monkeypatch.setenv(launcher.ROOTS_ENV, str(FIXTURES))
    assert launcher.target("fake_pkg.mod:deployment") is None, "a module:callable target is like_keras' own"
    with pytest.raises(lifecycle.Refused, match="no driver claims it"):
        launcher.target("net:nobody0")
    found = launcher.target("net:lkfake0")
    assert found.name == "net:lkfake0" and found.python == sys.executable
    assert found.env[launcher.ROOTS_ENV] == str(FIXTURES), "lk start hands the dev roots on to the unit"
    assert "owner = fake_launcher_driver:deployment" in found.describe


def test_release_lets_go_of_what_the_owner_holds_so_a_transport_node_can_take_it(monkeypatch):
    """like_keras A95 (`lk run --transport dora`): the launcher builds the owner to plan it, then a dora node builds it
    again and must take the device locks; `release` closes the owner module's HELD (driver_moteus_owner.launch's rack
    locks), which the launcher's build took."""
    lifecycle = pytest.importorskip("like_keras.lifecycle")
    if "release" not in lifecycle.Target.__dataclass_fields__:
        pytest.skip("this like_keras has no Target.release (A92)")
    monkeypatch.setenv(launcher.ROOTS_ENV, str(FIXTURES))
    found = launcher.target("net:lkfake0")
    found.build()
    import fake_launcher_driver

    held = list(fake_launcher_driver.HELD)
    assert held and not held[-1].closed
    found.release()
    assert all(handle.closed for handle in held) and not fake_launcher_driver.HELD


# ----- the gate: exactly one of part / owner, resolving, with a type -------------------------------------------------
TOML = """\
schema = "robot-driver/2"

[[driver]]
name = "driver_fake"
part_types = {types}
rulers = "tests/test_rulers.py"

[[driver.match]]
key = "net:lkfake9"
{run}
"""


def gate(tmp_path, run: str, types: str = '["servo"]', resolver=lambda repo, targets: {}) -> list[str]:
    repo = tmp_path / "driver_fake"
    (repo / "tests").mkdir(parents=True)
    (repo / ".git").mkdir()
    (repo / "tests" / "test_rulers.py").write_text("from robot_drivers.driver_rulers import DriverRulers\n")
    (repo / "robot-driver.toml").write_text(TOML.format(types=types, run=run))
    return registry.check(repo, roots=[tmp_path], discovery=lambda repo: None, resolver=resolver).problems


def test_a_part_or_an_owner_that_resolves_is_green(tmp_path):
    assert gate(tmp_path, 'part = "pkg.mod:Camera.from_device"') == []
    assert gate(tmp_path / "b", 'owner = "pkg.mod:deployment"') == []
    assert gate(tmp_path / "c", 'part = "pkg:part"\npart_type = "camera/rgbd"', types='["camera/rgbd", "servo"]') == []


def test_a_usb_match_must_run_something_and_a_bus_or_cpu_match_may_not(tmp_path):
    usb = TOML.replace('key = "net:lkfake9"', 'key = "usb:1209:2323"\nproduct = "fdcanusb"')
    repo = tmp_path / "driver_fake"
    (repo / "tests").mkdir(parents=True)
    (repo / ".git").mkdir()
    (repo / "tests" / "test_rulers.py").write_text("from robot_drivers.driver_rulers import DriverRulers\n")
    (repo / "robot-driver.toml").write_text(usb.format(types='["servo"]', run=""))
    problems = registry.check(repo, roots=[tmp_path], discovery=lambda repo: None,
                              resolver=lambda repo, targets: {}).problems
    assert any("declares neither part" in problem for problem in problems), problems
    assert not any("declares neither" in problem for problem in gate(tmp_path / "bus", "")), "a non-USB match may run nothing"


@pytest.mark.parametrize(("run", "types", "resolved", "reason"), [
    ('part = "a:b"\nowner = "c:d"', '["servo"]', {}, "declares both"),
    ('owner = "not a path"', '["servo"]', {}, "is not \"package.module:callable\""),
    ('part = "pkg.mod"', '["servo"]', {}, "is not \"package.module:callable\""),
    ('owner = "pkg:missing"', '["servo"]', {"pkg:missing": "AttributeError: no"}, "does not resolve to a callable"),
    ('part = "pkg:part"', '["servo", "camera/rgbd"]', {}, "part = needs part_type"),
    ('part = "pkg:part"', "[]", {}, "part = needs part_type"),
    ('part = "pkg:part"\npart_type = "camera/thermal"', '["servo"]', {}, "part_type 'camera/thermal' is not"),
    ('owner = "pkg:o"\npart_type = "servo"', '["servo"]', {}, "part_type is for a part = match"),
])
def test_the_gate_is_red_on_each_wrong_run_declaration(tmp_path, run, types, resolved, reason):
    problems = gate(tmp_path, run, types, resolver=lambda repo, targets: {t: why for t, why in resolved.items()
                                                                          if t in targets})
    assert any(reason in problem for problem in problems), problems


def test_the_resolver_imports_in_the_drivers_env_and_calls_nothing(tmp_path):
    package = tmp_path / "site" / "probe_pkg"
    package.mkdir(parents=True)
    (package / "__init__.py").write_text(textwrap.dedent("""\
        CALLED = []
        def deployment(device):
            raise SystemExit("the gate must never call a builder")
        class Camera:
            @classmethod
            def from_device(cls, device):
                raise SystemExit("never called either")
        NOT_CALLABLE = 3
        """))
    failed = registry.probe_targets([sys.executable], ["probe_pkg:deployment", "probe_pkg:Camera.from_device",
                                                       "probe_pkg:missing", "probe_pkg:NOT_CALLABLE", "nope_pkg:x"],
                                    extra_path=[tmp_path / "site"])
    assert sorted(failed) == ["nope_pkg:x", "probe_pkg:NOT_CALLABLE", "probe_pkg:missing"], failed
    assert "not callable" in failed["probe_pkg:NOT_CALLABLE"] and "ModuleNotFoundError" in failed["nope_pkg:x"]


# ----- the default owner never asks the part -------------------------------------------------------------------------
class SpyPart:
    """A part whose every method raises: building the default owner may construct it, never call it."""

    def __init__(self) -> None:
        self.__dict__["touched"] = []

    def __getattr__(self, name):
        self.__dict__["touched"].append(name)
        raise AssertionError(f"the default owner asked the part for {name!r} while building")

    def settings(self):
        raise AssertionError("settings() opens a camera's SDK: never at build time")

    def open(self):
        raise AssertionError("open() at build time")


@pytest.mark.parametrize("part_type", ["servo", "camera/rgbd"])
def test_building_the_default_owner_calls_nothing_on_the_part(part_type):
    pytest.importorskip("like_keras")
    pytest.importorskip("robot_components")
    spy = SpyPart()
    deployment = launcher.part_deployment(spy, part_type)
    assert spy.__dict__["touched"] == [], spy.__dict__["touched"]
    assert deployment.describe()["exposed"], "every port of the one component is exposed"




# ----- real `lk` processes for the fake driver (no systemd here; like_keras tests the real unit) -----------------------
@pytest.fixture
def fake_env(tmp_path, monkeypatch):
    pytest.importorskip("like_keras.lifecycle")
    runtime = tmp_path / "rt"
    runtime.mkdir()
    # WHY LK_TARGETS too: the entry point is registered once robot_drivers is (re)installed; the dev venv may predate it
    env = {**os.environ, "XDG_RUNTIME_DIR": str(runtime), launcher.ROOTS_ENV: str(FIXTURES),
           "LK_TARGETS": "robot_drivers.launcher:target", "FAKE_LAUNCHER_ROWS": str(tmp_path / "rows.jsonl")}
    for key in ("NOTIFY_SOCKET", "INVOCATION_ID", "LK_UNIT"):
        env.pop(key, None)
    for key in ("XDG_RUNTIME_DIR", launcher.ROOTS_ENV):
        monkeypatch.setenv(key, env[key])
    return env


def lk(env, *args):
    done = subprocess.run([sys.executable, "-m", "like_keras.cli", *args], env=env, capture_output=True, text=True,
                          timeout=120)
    return done.returncode, json.loads(done.stdout.strip().splitlines()[-1]), done


class Running:
    def __init__(self, env, device):
        self.process = subprocess.Popen([sys.executable, "-m", "like_keras.cli", "run", device], env=env,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=lambda: [self.lines.append(line.rstrip()) for line in self.process.stdout],
                         daemon=True).start()

    def ready(self, timeout_s=60.0) -> dict:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for line in self.lines:
                if line.startswith("{") and json.loads(line).get("state") == "running":
                    return json.loads(line)
            if self.process.poll() is not None:
                break
            time.sleep(0.05)
        raise AssertionError(f"lk run never served: {self.lines} (exit {self.process.poll()})")

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        return self.process.wait(timeout=30)


def served_pid(name):
    from like_keras import names
    from like_keras.attach import request

    hello, _, connection = request(names.address(name))
    connection.close()
    return hello["pid"]


@pytest.mark.parametrize("device", ["net:lkfake0", "net:lkfake1"])  # owner = ..., and the default deployment of part =
def test_lk_runs_the_fake_device_start_refuses_it_and_stop_ends_it(fake_env, device):
    script = Running(fake_env, device)
    try:
        served = script.ready()
        assert served_pid(device) == script.process.pid == served["pid"]
        code, row, done = lk(fake_env, "status", device, "--json")
        assert (code, row["state"], set(row)) == (0, "running", KEYS), done.stderr
        code, row, _ = lk(fake_env, "start", device)
        assert code == 3 and row["state"] == "already-running" and "attach to it, or stop it first" in row["why"]
        code, row, _ = lk(fake_env, "stop", device)
        assert (code, row["state"]) == (0, "stopped")
        script.process.wait(timeout=30)
    finally:
        script.stop()
    again = Running(fake_env, device)
    try:
        assert again.ready()["pid"] == again.process.pid, "a stopped device's name can be run again"
    finally:
        again.stop()


def test_lk_refuses_an_unclaimed_device_with_the_reason(fake_env):
    code, row, _ = lk(fake_env, "start", "net:nobody0")
    assert (code, row["state"]) == (11, "refused") and "no driver claims it" in row["why"]
    code, row, _ = lk(fake_env, "run", "net:nobody0")
    assert code == 11 and "no driver claims it" in row["why"]


def test_the_robot_drivers_cli_has_no_lifecycle_verbs():
    for verb in ("launch", "owner", "owners"):
        done = subprocess.run([sys.executable, "-m", "robot_drivers.registry", verb, "--help"], capture_output=True,
                              text=True, timeout=60)
        assert done.returncode == 2, f"robot-drivers {verb} is gone: `lk start|status` (like_keras) replaces it"
