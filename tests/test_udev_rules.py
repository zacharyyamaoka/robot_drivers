"""The generated udev rules (docs/peps/0006, amendment "no-serial devices and node permissions"): a device with no USB
serial (the OBSBOT Tiny 4K, `usb:3564:fef4@<port>`) starts on plug-in too, named by its port; and every claimed device's
nodes (its USB device node, its ttys, its video4linux nodes) are group plugdev, mode 0660, without depending on any other
rules file. One file, so one sudo line installs it. Pure text tests plus `udevadm verify`; nothing opens a device.

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_udev_rules.py -q
"""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from robot_drivers import deploy, devices, launcher, registry

FDCANUSB = devices.Match("usb:0483:5740", manufacturer="mjbots", product="fdcanusb",
                         owner="driver_moteus_owner.launch:deployment")
OBSBOT = devices.Match("usb:3564:fef4", manufacturer="Remo Tech", product="OBSBOT Tiny 4K", part="driver_obsbot:from_device")


def rules_for(*matches) -> list[str]:
    declarations = [registry.Declaration(repo=Path("/x/driver"), name="driver", part_types=("servo",), rulers="t.py",
                                         matches=tuple(matches))]
    return [line for line in launcher.udev_rules(declarations).splitlines() if line and not line.startswith("#")]


def test_a_serial_device_keeps_exactly_todays_rule():
    assert (
        'ACTION=="add", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="0483", ATTR{idProduct}=="5740", '
        'ATTR{manufacturer}=="*[mM][jJ][bB][oO][tT][sS]*", ATTR{product}=="*[fF][dD][cC][aA][nN][uU][sS][bB]*", '
        'ATTR{serial}=="?*", TAG+="systemd", ENV{SYSTEMD_ALIAS}+="/dev/lk/usb:0483:5740:$attr{serial}", '
        'ENV{SYSTEMD_USER_WANTS}+="lk-plug@usb:0483:5740:$attr{serial}.service"') in rules_for(FDCANUSB)


def test_a_device_without_a_serial_starts_by_its_port():
    no_serial = [line for line in rules_for(OBSBOT) if 'ATTR{serial}==""' in line]
    assert no_serial == [
        'ACTION=="add", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="3564", ATTR{idProduct}=="fef4", '
        'ATTR{manufacturer}=="*[rR][eE][mM][oO] [tT][eE][cC][hH]*", '
        'ATTR{product}=="*[oO][bB][sS][bB][oO][tT] [tT][iI][nN][yY] 4[kK]*", ATTR{serial}=="", TAG+="systemd", '
        'ENV{SYSTEMD_ALIAS}+="/dev/lk/usb:3564:fef4:port$attr{busnum}_$attr{devpath}", '
        'ENV{SYSTEMD_USER_WANTS}+="lk-plug@usb:3564:fef4:port$attr{busnum}_$attr{devpath}.service"']


@pytest.mark.parametrize(("instance", "name"), [
    ("usb:3564:fef4:port1_5.1.1", "usb:3564:fef4@1-5.1.1"),
    ("usb:3564:fef4:port3_2", "usb:3564:fef4@3-2"),
    ("usb:0483:5740:272813EF", "usb:0483:5740:272813EF"),  # a serial name is its own instance
    ("net:lkfake0", "net:lkfake0"),
])
def test_the_unit_instance_and_the_device_name_round_trip(instance, name):
    assert launcher.name_of_instance(instance) == name
    assert launcher.unit_instance(name) == instance
    assert launcher.unit_of(name) == f"lk-owner@{instance}.service"


def test_a_port_instance_needs_no_systemd_escaping():
    # WHY no '-' in it: %I unescapes '-' to '/', and the /dev/lk alias's device unit escapes '-' as \x2d
    instance = launcher.unit_instance("usb:3564:fef4@1-5.1.1")
    if shutil.which("systemd-escape"):
        assert subprocess.run(["systemd-escape", instance], capture_output=True, text=True).stdout.strip() == instance
        unit = subprocess.run(["systemd-escape", "--path", "--suffix=device", f"/dev/lk/{instance}"],
                              capture_output=True, text=True).stdout.strip()
        assert unit == f"dev-lk-{instance}.device", "lk-plug@'s BindsTo=dev-lk-%i.device names the alias udev gives"


@pytest.mark.parametrize(("subsystem", "parent"), [("tty", True), ("video4linux", True), ("usb", False)])
def test_every_claimed_devices_nodes_are_plugdev_0660(subsystem, parent):
    attr = "ATTRS" if parent else "ATTR"
    for match, vendor, product in ((FDCANUSB, "0483", "5740"), (OBSBOT, "3564", "fef4")):
        lines = [line for line in rules_for(match) if f'SUBSYSTEM=="{subsystem}"' in line and 'GROUP="plugdev"' in line]
        assert len(lines) == 1, (subsystem, rules_for(match))
        line = lines[0]
        assert line.startswith('ACTION!="remove", ')
        assert f'{attr}{{idVendor}}=="{vendor}"' in line and f'{attr}{{idProduct}}=="{product}"' in line
        assert f'{attr}{{product}}==' in line, "narrowed by the product string, as the claim is"
        assert line.endswith('GROUP="plugdev", MODE="0660"') or 'GROUP="plugdev", MODE="0660"' in line
        if subsystem == "usb":
            assert 'ENV{DEVTYPE}=="usb_device"' in line


def test_a_usb_match_that_runs_nothing_still_gets_node_permissions_but_no_start():
    plain = devices.Match("usb:8086:0b07", product="RealSense")
    lines = rules_for(plain)
    assert not any("SYSTEMD_USER_WANTS" in line for line in lines)
    assert sum('GROUP="plugdev"' in line for line in lines) == 3


@pytest.mark.skipif(shutil.which("udevadm") is None, reason="no udevadm")
def test_the_whole_file_verifies(tmp_path):
    declarations = [registry.Declaration(repo=Path("/x/d"), name="d", part_types=("servo",), rulers="t.py",
                                         matches=(FDCANUSB, OBSBOT, devices.Match("usb:8086:0b07", product="RealSense")))]
    path = tmp_path / launcher.UDEV_FILE
    path.write_text(launcher.udev_rules(declarations))
    done = subprocess.run(["udevadm", "verify", str(path)], capture_output=True, text=True)
    assert done.returncode == 0, done.stdout + done.stderr


def test_the_sudo_line_reloads_and_retriggers_plugged_devices(tmp_path, monkeypatch):
    monkeypatch.setenv(launcher.ROOTS_ENV, str(Path(__file__).resolve().parent / "fixtures"))
    _, staged, sudo = launcher.install_rules(unit_dir=tmp_path / "u", staged=tmp_path / "r.rules", python="/py", reload=False)
    assert sudo == (f"sudo install -m 0644 {staged} /etc/udev/rules.d/90-lk-owner.rules && sudo udevadm control --reload "
                    "&& sudo udevadm trigger --subsystem-match=usb --subsystem-match=tty --subsystem-match=video4linux "
                    "--action=add")


def test_the_deployed_obsbot_gets_the_no_serial_form():
    if "driver_obsbot" not in deploy.records():
        pytest.skip("driver_obsbot is not deployed on this machine")
    text = launcher.udev_rules(launcher.declarations())
    assert 'ATTR{idVendor}=="3564", ATTR{idProduct}=="fef4"' in text
    assert 'lk-plug@usb:3564:fef4:port$attr{busnum}_$attr{devpath}.service' in text


def test_the_runner_resolves_a_port_instance_to_the_plugged_no_serial_device(tmp_path, monkeypatch):
    folder = tmp_path / "sys" / "bus" / "usb" / "devices" / "1-5.1.1"
    folder.mkdir(parents=True)
    for name, value in {"idVendor": "3564", "idProduct": "fef4", "manufacturer": "Remo Tech Co., Ltd.",
                        "product": "OBSBOT Tiny 4K", "busnum": "1", "devpath": "5.1.1", "bDeviceClass": "ef"}.items():
        (folder / name).write_text(value + "\n")
    monkeypatch.setenv(launcher.SYSFS_ENV, str(tmp_path))
    address, usb = launcher.resolve("usb:3564:fef4:port1_5.1.1")  # what the unit's %I hands the runner
    assert usb is not None and usb.port == "1-5.1.1" and usb.serial is None
    assert launcher.device_name(usb) == "usb:3564:fef4@1-5.1.1", "the socket / lock name keeps the port"
