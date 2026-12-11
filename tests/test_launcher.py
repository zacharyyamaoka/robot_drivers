"""The Component Launcher (docs/peps/0006): plan()'s table, the device's name, the generated udev rules and units, the
gate's `part =` / `owner =` rule with a mutation per way to get it wrong, the default owner that never asks the part,
and a real owner process for the fake driver (attach, already owned, replace with a queue). No device is opened: the
fake driver (tests/fixtures/fake_launcher_driver) claims network-interface names no machine has.

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_launcher.py -q

The systemd half (the real `systemctl --user start lk-owner@...`) is tools/launcher_lifecycle.py: it changes the
user's service manager, so it is a script run on purpose, not a test.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import textwrap
import threading
import time
from pathlib import Path

import pytest

from robot_drivers import devices, launcher, registry
from robot_drivers.launcher import Claim, Seen, plan

FIXTURES = Path(__file__).resolve().parent / "fixtures"
FAKE = FIXTURES / "fake_launcher_driver"
NAME = "usb:0483:5740:272813EF"
MOTEUS = Claim("driver_moteus", "driver_moteus_owner.launch:deployment", True)


# ----- plan(): PEP 0006's sketch, every row, plus the amendment's "nothing to run" ----------------------------------
@pytest.mark.parametrize(("label", "claims", "seen", "replace", "action", "why"), [
    ("first plug-in", [MOTEUS], Seen(), False, "start",
     f"start driver_moteus_owner.launch:deployment as {NAME}"),
    ("second plug-in event (race)", [MOTEUS], Seen(lock_holder="pid 812 lk-owner@"), False, "attach",
     f"pid 812 lk-owner@ is starting; wait for {NAME} to answer"),
    ("already owned", [MOTEUS], Seen(socket_answers=True, lock_holder="pid 812 lk-owner@"), False, "attach",
     f"{NAME} already has an owner (pid 812 lk-owner@)"),
    ("rig owns it", [MOTEUS], Seen(socket_answers=True, lock_holder="pid 4410 fivebar deployment"), False, "attach",
     f"{NAME} already has an owner (pid 4410 fivebar deployment)"),
    ("rig takes over", [MOTEUS], Seen(socket_answers=True, lock_holder="pid 812 lk-owner@"), True, "start",
     "replace pid 812 lk-owner@: it releases, then the new owner takes the name"),
    ("stray moteus_tool", [MOTEUS], Seen(tty_holders=("pid 3212 python3",)), False, "refuse",
     "held without the lock by pid 3212 python3: no owner can open it safely"),
    ("generic ST serial port", [Claim("driver_moteus", "x:y", False)], Seen(), False, "refuse",
     "vid:pid-only claim: would open someone else's device"),
    ("unclaimed", [], Seen(), False, "refuse", "no driver claims it (unclaimed device)"),
    ("two drivers", [MOTEUS, Claim("driver_other", "a:b", True)], Seen(), False, "refuse",
     "claimed by 2 drivers: ['driver_moteus', 'driver_other']"),
    ("nothing to run", [Claim("driver_x", "", True)], Seen(), False, "refuse",
     "driver_x declares no part = or owner = on this match: nothing to run"),
    ("owner holding its own tty", [MOTEUS], Seen(socket_answers=True, lock_holder="pid 812 lk-owner@",
                                                  tty_holders=("pid 812 python3",)), False, "attach",
     f"{NAME} already has an owner (pid 812 lk-owner@)"),
])
def test_plan_reads_as_the_peps_table(label, claims, seen, replace, action, why):
    decided = plan(NAME, claims, seen, replace=replace)
    assert (decided.action, decided.why) == (action, why), label


# ----- the device's name --------------------------------------------------------------------------------------------
def test_the_name_drops_the_port_when_a_serial_names_the_device():
    usb = devices.UsbDevice(0x0483, 0x5740, "mjbots", "fdcanusb", serial="272813EF", port="1-3")
    assert launcher.device_name(usb) == NAME
    assert launcher.device_name("usb:0483:5740:272813EF@1-7") == NAME  # moved to another port: the same name
    assert launcher.device_name("usb:0483:5740@1-3") == "usb:0483:5740@1-3"  # no serial: the port is its identity
    assert launcher.device_name("net:lkfake0") == "net:lkfake0"
    with pytest.raises(launcher.Refused, match="cannot be an owner name"):
        launcher.device_name("tty:/dev/ttyACM0")


@pytest.mark.skipif(shutil.which("systemd-escape") is None, reason="no systemd-escape on this machine")
@pytest.mark.parametrize("name", [NAME, "net:lkfake0", "usb:1209:2323:ab-c.d"])  # no-serial names: test_udev_rules.py
def test_the_unit_instance_is_systemd_escape(name):
    stock = subprocess.run(["systemd-escape", name], capture_output=True, text=True, check=True).stdout.strip()
    assert launcher.unit_instance(name) == stock
    assert launcher.unit_of(NAME) == f"lk-owner@{NAME}.service"


# ----- generated rules and units -------------------------------------------------------------------------------------
def test_udev_rules_come_from_the_registry_matches_that_run_something():
    declarations = [registry.Declaration(
        repo=Path("/x/driver_moteus"), name="driver_moteus", part_types=("servo", "can_bus"), rulers="t.py",
        matches=(devices.Match("usb:0483:5740", product="fdcanusb", owner="driver_moteus_owner.launch:deployment"),
                 devices.Match("usb:1209:2323", manufacturer="mjbots", product="fdcanusb", owner="m:o"),
                 devices.Match("usb:8086:0b07", product="RealSense"),  # runs nothing: no rule
                 devices.Match("can:pi3hat:1", owner="m:o")))]  # no plug event: no rule
    text = launcher.udev_rules(declarations)
    rules = [line for line in text.splitlines() if line.startswith("ACTION==") and 'ATTR{serial}=="?*"' in line]
    assert len(rules) == 2, text
    assert rules[0] == (
        'ACTION=="add", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="0483", ATTR{idProduct}=="5740", '
        'ATTR{product}=="*[fF][dD][cC][aA][nN][uU][sS][bB]*", ATTR{serial}=="?*", TAG+="systemd", '
        'ENV{SYSTEMD_ALIAS}+="/dev/lk/usb:0483:5740:$attr{serial}", '
        'ENV{SYSTEMD_USER_WANTS}+="lk-plug@usb:0483:5740:$attr{serial}.service"')
    assert 'ATTR{manufacturer}=="*[mM][jJ][bB][oO][tT][sS]*"' in rules[1]


@pytest.mark.skipif(shutil.which("udevadm") is None, reason="no udevadm")
def test_the_generated_rules_parse_as_udev_rules(tmp_path):
    declarations = [registry.Declaration(repo=Path("/x"), name="d", part_types=("servo",), rulers="t.py",
                                         matches=(devices.Match("usb:0483:5740", product="fdcanusb", owner="m:o"),))]
    path = tmp_path / launcher.UDEV_FILE
    path.write_text(launcher.udev_rules(declarations))
    done = subprocess.run(["udevadm", "verify", str(path)], capture_output=True, text=True)
    if "Unknown command" in done.stderr or "invalid option" in done.stderr:
        pytest.skip("udevadm verify needs systemd 254+")
    assert done.returncode == 0, done.stdout + done.stderr


@pytest.mark.skipif(shutil.which("systemd-analyze") is None, reason="no systemd-analyze")
def test_the_unit_templates_verify(tmp_path):
    # WHY instance "verify", not a device name: systemd-analyze verify reads a ':' in a file name as a path separator
    # ("Couldn't process aliases"); systemctl itself takes usb:0483:... instances (tools/launcher_lifecycle.py runs one)
    instances = []
    for file_name, text in launcher.unit_files(sys.executable).items():
        instance = tmp_path / file_name.replace("@.", "@verify.")
        instance.write_text(text)
        instances.append(str(instance))
    done = subprocess.run(["systemd-analyze", "--user", "verify", *instances], capture_output=True, text=True)
    assert done.returncode == 0 and not done.stdout.strip() and not done.stderr.strip(), done.stdout + done.stderr
    owner = launcher.unit_files(sys.executable)["lk-owner@.service"]
    for line in ("Type=notify", "Restart=on-failure", "SuccessExitStatus=10", "RestartPreventExitStatus=10 11",
                 f"ExecStart={sys.executable} -m robot_drivers.launcher owner %I"):
        assert line in owner.splitlines()
    plug = launcher.unit_files(sys.executable)["lk-plug@.service"]
    for line in ("BindsTo=dev-lk-%i.device", "Wants=lk-owner@%i.service", "PropagatesStopTo=lk-owner@%i.service"):
        assert line in plug.splitlines()


def test_install_rules_writes_units_and_stages_rules_but_never_runs_sudo(tmp_path, monkeypatch):
    monkeypatch.setenv(launcher.ROOTS_ENV, str(FIXTURES))
    written, staged, sudo = launcher.install_rules(unit_dir=tmp_path / "units", staged=tmp_path / "90.rules",
                                                   python="/py", reload=False)
    assert sorted(p.name for p in written) == ["lk-owner@.service", "lk-plug@.service"]
    assert staged.read_text().startswith("# Generated by `robot-drivers install-rules`")
    assert sudo.startswith(f"sudo install -m 0644 {staged} /etc/udev/rules.d/90-lk-owner.rules && sudo udevadm control --reload")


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


# ----- a real owner process for the fake driver (no systemd here) ------------------------------------------------------
@pytest.fixture
def fake_env(tmp_path, monkeypatch):
    pytest.importorskip("like_keras.names")
    runtime = tmp_path / "rt"
    runtime.mkdir()
    env = {**os.environ, "XDG_RUNTIME_DIR": str(runtime), launcher.ROOTS_ENV: str(FIXTURES),
           "FAKE_LAUNCHER_ROWS": str(tmp_path / "rows.jsonl")}
    env.pop("NOTIFY_SOCKET", None)
    env.pop("INVOCATION_ID", None)
    for key in ("XDG_RUNTIME_DIR", launcher.ROOTS_ENV):
        monkeypatch.setenv(key, env[key])
    return env


class Process:
    def __init__(self, env, *args):
        self.process = subprocess.Popen([sys.executable, "-m", "robot_drivers.launcher", *args], env=env,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=lambda: [self.lines.append(line.rstrip()) for line in self.process.stdout],
                         daemon=True).start()

    def wait_for(self, prefix, count=1, timeout_s=30.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            found = [line for line in self.lines if line.startswith(prefix)]
            if len(found) >= count:
                return found[-1]
            time.sleep(0.05)
        raise AssertionError(f"no {prefix!r} x{count}: {self.lines} (exit {self.process.poll()})")

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
        return self.process.wait(timeout=20)


def served_pid(name):
    from like_keras.attach import request

    hello, _, connection = request(launcher.address_of(name))
    connection.close()
    return hello["pid"]


@pytest.mark.parametrize("device", ["net:lkfake0", "net:lkfake1"])  # owner = ..., and the default owner of part = ...
def test_the_owner_runner_serves_the_fake_device_and_a_second_one_attaches(fake_env, device):
    first = Process(fake_env, "owner", device)
    try:
        first.wait_for("ready")
        assert served_pid(device) == first.process.pid, "exec kept the pid systemd watches"
        second = Process(fake_env, "owner", device)
        assert second.process.wait(timeout=30) == 0
        assert any("already has an owner" in line for line in second.lines), second.lines
        assert launcher.launch(device) == launcher.address_of(device)  # attach: no unit needed
    finally:
        first.stop()


def test_owner_replace_hands_over_and_the_replaced_owner_takes_it_back(fake_env):
    first = Process(fake_env, "owner", "net:lkfake0")
    second = None
    try:
        first.wait_for("ready")
        second = Process(fake_env, "owner", "net:lkfake0", "--replace")
        second.wait_for("ready")
        assert served_pid("net:lkfake0") == second.process.pid
        assert first.process.poll() is None, "the replaced owner waits in line"
        second.stop()
        first.wait_for("ready", count=2)
        assert served_pid("net:lkfake0") == first.process.pid
    finally:
        if second is not None:
            second.stop()
        first.stop()


def test_owner_refuses_an_unclaimed_device_with_the_refused_code(fake_env):
    done = subprocess.run([sys.executable, "-m", "robot_drivers.launcher", "owner", "net:nobody0"], env=fake_env,
                          capture_output=True, text=True, timeout=60)
    assert done.returncode == launcher.EXIT_REFUSED
    assert "no driver claims it" in done.stderr.strip().splitlines()[-1]


def test_launch_refuses_with_the_reason_as_the_last_stderr_line(fake_env):
    done = subprocess.run([sys.executable, "-m", "robot_drivers.registry", "launch", "net:nobody0"], env=fake_env,
                          capture_output=True, text=True, timeout=60)
    assert done.returncode != 0 and "no driver claims it" in done.stderr.strip().splitlines()[-1]
    helped = subprocess.run([sys.executable, "-m", "robot_drivers.registry", "launch", "--help"], env=fake_env,
                            capture_output=True, text=True, timeout=60)
    assert helped.returncode == 0
