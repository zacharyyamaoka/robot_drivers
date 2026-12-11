"""D0, vendor only, on the real device: the gate runs a driver's own examples/00_vendor_only.py against each device the
driver claims that is plugged in now, and the rung passes only when that script exits 0.

Hardware-free: a recorded sysfs tree stands in for the plugged device and a stand-in script for the vendor example.
The ruler must be able to say no (a script that exits non-zero fails D0), and it never touches a device unless asked
(ROBOT_DRIVERS_HARDWARE=1 or `status --run --hardware`), never inside the no-device sandbox, and never one another
process holds open.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

from robot_drivers import vendor_only
from robot_drivers.registry import load

FDCANUSB = {"idVendor": "1209", "idProduct": "2323", "manufacturer": "mjbots", "product": "fdcanusb",
            "serial": "272813EF", "bDeviceClass": "02", "busnum": "1", "devpath": "3"}
DECLARATION = """\
schema = "robot-driver/2"

[[driver]]
name = "driver_fake"
part_types = ["servo"]
rulers = "tests/test_rulers.py::TestRulers"

[[driver.match]]
key = "usb:1209:2323"
manufacturer = "mjbots"
product = "fdcanusb"
contract = "can_bus"
{vendor_only}"""
VENDOR_ONLY = """
[[vendor_only]]
driver = "driver_fake"
script = "examples/00_vendor_only.py"
args = ["--fdcanusb", "{tty}", "--serial", "{serial}"]
env = { FAKE_REAL = "1" }
"""
SCRIPT = """\
import os, sys
from pathlib import Path
Path(__file__).with_name("argv.txt").write_text(" ".join(sys.argv[1:]) + " env=" + os.environ.get("FAKE_REAL", ""))
print("mode 0")
sys.exit({code})
"""


def sysfs(root: Path, *, plugged: bool = True) -> Path:
    """A recorded /sys with one fdcanusb on port 1-3 whose ACM interface is ttyACM0 (or nothing plugged)."""
    devices = root / "sys" / "bus" / "usb" / "devices"
    devices.mkdir(parents=True)
    if plugged:
        folder = devices / "1-3"
        (folder / "1-3:1.1" / "tty" / "ttyACM0").mkdir(parents=True)
        for name, value in FDCANUSB.items():
            (folder / name).write_text(value + "\n")
    return root


def repo(tmp_path: Path, *, code: int = 0, declared: bool = True) -> Path:
    path = tmp_path / "driver_fake"
    (path / "examples").mkdir(parents=True)
    (path / "robot-driver.toml").write_text(DECLARATION.format(vendor_only=VENDOR_ONLY if declared else ""))
    (path / "examples" / "00_vendor_only.py").write_text(SCRIPT.format(code=code))
    return path


def d0(tmp_path, *, code=0, declared=True, plugged=True, enabled=True, holders=None, monkeypatch=None):
    declaration = load(repo(tmp_path, code=code, declared=declared))[0]
    return vendor_only.cell(declaration, enabled=enabled, sysfs_root=sysfs(tmp_path / "root", plugged=plugged),
                            interpreter=[sys.executable], holders=holders or (lambda nodes: {}))


@pytest.fixture(autouse=True)
def outside_the_sandbox(monkeypatch):
    monkeypatch.delenv("BAM_LANE_NO_DEVICES", raising=False)


def test_a_vendor_script_that_exits_0_on_the_plugged_device_passes(tmp_path):
    cell = d0(tmp_path)
    assert cell.status == "pass", cell.reasons
    assert cell.passed == 1
    argv = (tmp_path / "driver_fake" / "examples" / "argv.txt").read_text()
    assert argv == "--fdcanusb /dev/ttyACM0 --serial 272813EF env=1"  # the device's own node and serial, and the env


def test_a_vendor_script_that_exits_non_zero_fails_d0(tmp_path):
    cell = d0(tmp_path, code=3)
    assert cell.status == "fail"
    assert cell.failed == 1
    assert "exit 3" in cell.reasons[0] and "mode 0" in cell.reasons[0]  # the exit code and what it printed


def test_nothing_plugged_skips_with_the_reason(tmp_path):
    cell = d0(tmp_path, plugged=False)
    assert cell.status == "skip"
    assert "plugged in" in cell.reasons[0]


def test_it_never_touches_a_device_unless_asked(tmp_path):
    cell = d0(tmp_path, enabled=False)
    assert cell.status == "skip"
    assert vendor_only.ENV in cell.reasons[0]
    assert not (tmp_path / "driver_fake" / "examples" / "argv.txt").exists()


def test_it_never_runs_inside_the_no_device_sandbox(tmp_path, monkeypatch):
    monkeypatch.setenv("BAM_LANE_NO_DEVICES", "1")
    cell = d0(tmp_path)
    assert cell.status == "skip" and "sandbox" in cell.reasons[0]
    assert not (tmp_path / "driver_fake" / "examples" / "argv.txt").exists()


def test_a_device_another_process_holds_is_skipped_naming_the_holder(tmp_path):
    cell = d0(tmp_path, holders=lambda nodes: {node: [4242] for node in nodes})
    assert cell.status == "skip"
    assert "4242" in cell.reasons[0]
    assert not (tmp_path / "driver_fake" / "examples" / "argv.txt").exists()


def test_a_driver_that_declares_no_vendor_only_script_is_not_declared(tmp_path):
    cell = d0(tmp_path, declared=False)
    assert cell.status == "not declared"


def test_the_capture_node_is_the_video_node_with_index_0(tmp_path):
    folder = tmp_path / "1-2"
    for name, index in (("video11", "1"), ("video10", "0")):
        node = folder / "1-2:1.0" / "video4linux" / name
        node.mkdir(parents=True)
        (node / "index").write_text(index + "\n")
    assert vendor_only.nodes(folder, tmp_path)["video"] == "/dev/video10"


def test_check_names_a_vendor_only_table_it_does_not_understand(tmp_path):
    from robot_drivers.registry import strict_load

    path = repo(tmp_path)
    toml = path / "robot-driver.toml"
    toml.write_text(toml.read_text().replace('script = "examples/00_vendor_only.py"', 'script = "examples/missing.py"\nscrpit = 1'))
    declarations, problems = strict_load(path)
    assert any("scrpit" in problem for problem in problems), problems
    assert any("missing.py" in problem for problem in problems), problems


def test_an_owner_holding_the_usbfs_node_counts_as_holding_the_device(tmp_path):
    folder = tmp_path / "6-2"
    (folder / "6-2:1.0" / "video4linux" / "video2").mkdir(parents=True)
    (folder / "busnum").write_text("6\n")
    (folder / "devnum").write_text("2\n")
    assert vendor_only.all_nodes(folder) == ["/dev/video2", "/dev/bus/usb/006/002"]  # librealsense opens the usbfs node


def test_an_older_robot_drivers_check_accepts_the_declaration(tmp_path):
    """The D0 table sits beside [[driver]], never in it: an older check refuses unknown [[driver]] fields (the realsense
    deploy went red on a runner at 0bde280), and an older reader ignores an unknown top-level table."""
    import tomllib

    from robot_drivers.registry import DRIVER_FIELDS

    data = tomllib.loads((repo(tmp_path) / "robot-driver.toml").read_text())
    old_fields = ("name", "part_types", "rulers", "backend", "rungs", "match", "utility")  # 0bde280's DRIVER_FIELDS
    assert set(data["driver"][0]) <= set(old_fields) and set(DRIVER_FIELDS) == set(old_fields)
