"""The device registry is a gate: `robot-drivers check` is red on every kind of wrong declaration and green only on a
driver that claims its own plugged device strongly and refuses a same-ids stranger (docs/peps/0005).

Each red case below is a mutation of one good driver repo: the gate must go red on it, with its reason. Nothing here opens
a device; the "plugged" devices are sysfs attribute files in a folder.

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_device_registry.py -q
"""

from __future__ import annotations

import json
import sys
import textwrap
from pathlib import Path

import pytest

from robot_drivers import devices, registry
from robot_drivers.registry import check, discover, main

FDCANUSB = {"idVendor": "1209", "idProduct": "2323", "manufacturer": "mjbots", "product": "fdcanusb", "serial": "272813EF",
            "busnum": "1", "devpath": "3", "bDeviceClass": "ef"}
GOOD_TOML = """\
schema = "robot-driver/2"

[[driver]]
name = "driver_fake"
part_types = ["servo"]
rulers = "tests/test_rulers.py"
backend = "twin"

[[driver.match]]
key = "usb:1209:2323"
manufacturer = "mjbots"
product = "fdcanusb"
part = "driver_fake:part"

[[driver.match]]
key = "can:pi3hat:1"
part = "driver_fake:part"
"""
RULERS = "from robot_drivers.driver_rulers import DriverRulers\n"
AGREEING = {"patterns": ["usb:1209:2323", "can:pi3hat:1"], "strings": {"usb:1209:2323": ["fdcanusb"]}}


def write_attrs(folder: Path, attrs: dict) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    for name, value in attrs.items():
        (folder / name).write_text(value + "\n")
    return folder


def make_repo(root: Path, name: str = "driver_fake", toml: str = GOOD_TOML, plugged: dict | None = None) -> Path:
    repo = root / name
    (repo / "tests").mkdir(parents=True)
    (repo / ".git").mkdir()
    (repo / "tests" / "test_rulers.py").write_text(RULERS)
    if toml is not None:
        (repo / "robot-driver.toml").write_text(toml)
    for folder, attrs in (plugged if plugged is not None else {"fdcanusb-1-3": FDCANUSB}).items():
        write_attrs(repo / "tests" / "data" / "plugged" / folder, attrs)
    return repo


def red(repo: Path, roots: list[Path], discovery=lambda repo: AGREEING, modules=lambda repo, names: {},
        resolver=lambda repo, targets: {}) -> list[str]:
    result = check(repo, roots=roots, discovery=discovery, modules=modules, resolver=resolver)
    return result.problems


# ----- the static declaration: robot-driver.toml schema 2 ---------------------------------------------------------------
def test_schema_2_declares_matches_and_schema_1_still_loads_claiming_nothing(tmp_path):
    make_repo(tmp_path)
    old = GOOD_TOML.replace("robot-driver/2", "robot-driver/1").replace("driver_fake", "driver_old").split("[[driver.match]]")[0]
    make_repo(tmp_path, "driver_old", toml=old, plugged={})
    found = {d.name: d for d in discover([tmp_path])}
    assert [m.key for m in found["driver_fake"].matches] == ["usb:1209:2323", "can:pi3hat:1"]
    assert found["driver_fake"].matches[0] == devices.Match("usb:1209:2323", manufacturer="mjbots", product="fdcanusb",
                                                             contract="servo", part="driver_fake:part")
    assert found["driver_old"].matches == ()


def test_a_worktree_copy_is_not_another_driver(tmp_path):
    make_repo(tmp_path)
    copy = make_repo(tmp_path, "driver_fake-foc")
    (copy / ".git").rmdir()
    (copy / ".git").write_text("gitdir: /elsewhere/.git/worktrees/foc\n")
    assert [d.repo.name for d in discover([tmp_path])] == ["driver_fake"]


def test_the_hostname_placeholder_expands_to_this_machine(tmp_path, monkeypatch):
    monkeypatch.setattr(devices.socket, "gethostname", lambda: "bam-GPU")
    assert devices.Match("host:{hostname}").expanded_key == "host:bam-GPU"


# ----- the gate: green on a good driver, red on each kind of wrong one ------------------------------------------------
def test_a_good_driver_is_green(tmp_path):
    repo = make_repo(tmp_path)
    result = check(repo, roots=[tmp_path], discovery=lambda repo: AGREEING, resolver=lambda repo, targets: {})
    assert result.problems == [], result.problems
    assert result.ok
    assert [(p.fixture, p.strength, p.claimed_by, p.stranger_claimed) for p in result.plugged] == [
        ("fdcanusb-1-3", "strong", ["driver_fake"], False)]


def test_a_missing_declaration_is_red_not_green(tmp_path):
    repo = make_repo(tmp_path, toml=None)
    assert any("no robot-driver.toml" in problem for problem in red(repo, [tmp_path]))


def test_an_empty_declaration_is_red_not_green(tmp_path):
    repo = make_repo(tmp_path, toml='schema = "robot-driver/2"\n')
    assert any("declares no [[driver]]" in problem for problem in red(repo, [tmp_path]))


@pytest.mark.parametrize(("mutation", "reason"), [
    (lambda text: text.replace("robot-driver/2", "robot-driver/9"), "schema"),
    (lambda text: text + "\n[[driver.match]]\nkey = \"usb:zz\"\nproduct = \"x\"\n", "usb:zz"),
    (lambda text: text.replace('product = "fdcanusb"', 'prodcut = "fdcanusb"'), "prodcut"),
    (lambda text: text.replace("[[driver.match]]", "[[driver.matches]]", 1), "matches"),
    (lambda text: text.replace('schema = "robot-driver/2"', 'schema = "robot-driver/1"'), "robot-driver/1"),
    (lambda text: text + "\n[[driver]\n", "TOML"),
    (lambda text: text.replace('name = "driver_fake"\n', ""), "name"),
])
def test_an_invalid_schema_is_red(tmp_path, mutation, reason):
    repo = make_repo(tmp_path, toml=mutation(GOOD_TOML))
    problems = red(repo, [tmp_path])
    assert problems and any(reason in problem for problem in problems), problems


def test_a_usb_match_with_no_manufacturer_or_product_string_is_red(tmp_path):
    toml = GOOD_TOML.replace('manufacturer = "mjbots"\nproduct = "fdcanusb"\n', "")
    repo = make_repo(tmp_path, toml=toml)
    problems = red(repo, [tmp_path], discovery=lambda repo: {"patterns": AGREEING["patterns"], "strings": {}})
    assert any("usb:1209:2323" in problem and "no manufacturer or product string" in problem for problem in problems), problems


@pytest.mark.parametrize(("discovered", "reason"), [
    ({"patterns": ["usb:1209:2323", "can:pi3hat:1", "usb:0483:5740"], "strings": {}}, "usb:0483:5740"),  # TOML misses one
    ({"patterns": ["usb:1209:2323"], "strings": {}}, "can:pi3hat:1"),  # TOML claims one discovery does not
    ({"patterns": AGREEING["patterns"], "strings": {"usb:1209:2323": ["candleLight"]}}, "candleLight"),  # strings disagree
])
def test_a_toml_that_disagrees_with_discovery_matches_is_red(tmp_path, discovered, reason):
    repo = make_repo(tmp_path)
    problems = red(repo, [tmp_path], discovery=lambda repo: discovered)
    assert any("discovery" in problem and reason in problem for problem in problems), problems


def test_a_driver_with_no_discovery_module_is_only_checked_by_its_toml(tmp_path):
    repo = make_repo(tmp_path)
    assert red(repo, [tmp_path], discovery=lambda repo: None) == []


# ----- the plug-in replay (rung D-plug) --------------------------------------------------------------------------------
def test_a_usb_driver_with_no_recorded_device_is_red(tmp_path):
    repo = make_repo(tmp_path, plugged={})
    assert any("no recorded device" in problem for problem in red(repo, [tmp_path]))


def test_a_recorded_device_the_driver_does_not_claim_is_red(tmp_path):
    other = dict(FDCANUSB, product="CANable 2.0", manufacturer="Openlight Labs")
    repo = make_repo(tmp_path, plugged={"canable-1-4": other})
    assert any("canable-1-4" in problem and "not claimed" in problem for problem in red(repo, [tmp_path]))


def test_a_recorded_device_another_driver_also_claims_is_red(tmp_path):
    repo = make_repo(tmp_path)
    make_repo(tmp_path, "driver_candle", toml=GOOD_TOML.replace("driver_fake", "driver_candle"), plugged={})
    problems = red(repo, [tmp_path])
    assert any("driver_candle" in problem and "fdcanusb-1-3" in problem for problem in problems), problems


def test_a_weak_claim_on_the_recorded_device_is_red(tmp_path):
    # mutation: a second, string-less match on the same ids also claims the device; the strongest claim must still be
    # strong AND every usb match needs a string, so the gate names both
    toml = GOOD_TOML + '\n[[driver.match]]\nkey = "usb:1209:*"\n'
    repo = make_repo(tmp_path, toml=toml)
    problems = red(repo, [tmp_path], discovery=lambda repo: None)
    assert any("usb:1209:*" in problem for problem in problems), problems


def test_a_stranger_with_the_same_ids_claimed_is_red(tmp_path):
    # mutation: a match whose strings do not narrow anything (an empty-ish substring every device carries)
    toml = GOOD_TOML.replace('manufacturer = "mjbots"\nproduct = "fdcanusb"\n', 'product = ""\n')
    repo = make_repo(tmp_path, toml=toml)
    problems = red(repo, [tmp_path], discovery=lambda repo: None)
    assert problems, "an empty product string claims every device with those ids: must be red"


def test_the_stranger_is_the_recorded_device_with_other_strings():
    device = devices.UsbDevice(0x1209, 0x2323, manufacturer="mjbots", product="fdcanusb", serial="272813EF", port="1-3")
    other = devices.stranger(device)
    assert (other.vendor_id, other.product_id) == (device.vendor_id, device.product_id)
    assert "mjbots" not in other.manufacturer.lower() and "fdcanusb" not in other.product.lower()


# ----- claims and their strength (the same words RobotDx's Developer view uses) ----------------------------------------
@pytest.mark.parametrize(("match", "strength", "how"), [
    (devices.Match("usb:1209:2323", product="fdcanusb"), "strong", "vid:pid + product string"),
    (devices.Match("usb:1209:2323", manufacturer="MJBOTS"), "strong", "vid:pid + manufacturer string"),
    (devices.Match("usb:1209:2323"), "weak", "vid:pid only"),
    (devices.Match("usb:1209:*"), "weak", "vendor id only"),
    (devices.Match("usb:1209:2323:272813EF"), "strong", "vid:pid + serial"),
])
def test_a_claim_says_how_strong_it_is(match, strength, how):
    device = devices.UsbDevice(0x1209, 0x2323, manufacturer="mjbots", product="fdcanusb", serial="272813EF", port="1-3")
    found = devices.claim(match, device)
    assert (found.strength, found.how) == (strength, how)


def test_a_string_that_disagrees_is_no_claim():
    device = devices.UsbDevice(0x0483, 0x5740, manufacturer="STMicroelectronics", product="STM32 Virtual ComPort", serial="1", port="1-9")
    assert devices.claim(devices.Match("usb:0483:5740", product="fdcanusb"), device) is None


# ----- the CLI: add (udevadm info -a -> a rule), match (udevadm test), check ---------------------------------------------
def fake_sysfs(root: Path) -> Path:
    usb = write_attrs(root / "sys" / "bus" / "usb" / "devices" / "1-3", FDCANUSB)
    (usb / "remove").write_text("")  # a write-only control file in real sysfs: never copied
    interface = usb / "1-3:1.0"
    interface.mkdir()
    tty = root / "sys" / "class" / "tty" / "ttyACM0"
    tty.mkdir(parents=True)
    (tty / "device").symlink_to(interface)
    net = root / "sys" / "class" / "net" / "can0"
    net.mkdir(parents=True)
    (net / "device").symlink_to(interface)
    (root / "dev").mkdir()
    (root / "dev" / "ttyACM0").write_text("")
    return root


@pytest.mark.parametrize("spec", ["1-3", "/dev/ttyACM0", "can0"])
def test_add_from_device_writes_a_match_and_records_the_device(tmp_path, spec, capsys):
    sysroot = fake_sysfs(tmp_path / "machine")
    repo = make_repo(tmp_path / "home", toml=GOOD_TOML.replace("robot-driver/2", "robot-driver/1").split("[[driver.match]]")[0],
                     plugged={})
    assert main(["add", str(repo), "--from-device", spec, "--sysfs-root", str(sysroot)]) == 0
    out = capsys.readouterr().out
    assert '+key = "usb:1209:2323"' in out and '+manufacturer = "mjbots"' in out and '+product = "fdcanusb"' in out
    declaration = next(d for d in discover([tmp_path / "home"]) if d.name == "driver_fake")
    assert declaration.matches == (devices.Match("usb:1209:2323", manufacturer="mjbots", product="fdcanusb",
                                                             contract="servo"),)
    assert 'schema = "robot-driver/2"' in (repo / "robot-driver.toml").read_text()
    recorded = repo / "tests" / "data" / "plugged" / "fdcanusb-1-3"
    assert (recorded / "idVendor").read_text().strip() == "1209" and not (recorded / "remove").exists()
    # PEP 0006 (amendment 2026-12-11): a fresh match runs nothing yet; the gate's one remaining red names the next step
    problems = check(repo, roots=[tmp_path / "home"], discovery=lambda repo: None).problems
    assert len(problems) == 1 and "declares neither part" in problems[0], problems


def test_add_twice_changes_nothing_the_second_time(tmp_path, capsys):
    sysroot = fake_sysfs(tmp_path / "machine")
    repo = make_repo(tmp_path / "home", plugged={})
    before = (repo / "robot-driver.toml").read_text()
    assert main(["add", str(repo), "--from-device", "1-3", "--sysfs-root", str(sysroot)]) == 0
    assert (repo / "robot-driver.toml").read_text() == before  # the match was already there
    assert "already claims" in capsys.readouterr().out


def test_add_into_the_first_of_two_drivers_keeps_the_second_intact(tmp_path):
    sysroot = fake_sysfs(tmp_path / "machine")
    two = GOOD_TOML.split("[[driver.match]]")[0] + '\n[[driver]]\nname = "driver_two"\npart_types = ["servo"]\n' \
        'rulers = "tests/test_rulers.py"\n'
    repo = make_repo(tmp_path / "home", toml=two, plugged={})
    assert main(["add", str(repo), "--driver", "driver_fake", "--from-device", "1-3", "--sysfs-root", str(sysroot)]) == 0
    found = {d.name: d for d in discover([tmp_path / "home"])}
    assert [m.key for m in found["driver_fake"].matches] == ["usb:1209:2323"] and found["driver_two"].matches == ()


def test_match_says_which_driver_claims_each_plugged_device(tmp_path, capsys):
    sysroot = fake_sysfs(tmp_path / "machine")
    make_repo(tmp_path / "home")
    assert main(["match", "--sysfs-root", str(sysroot), "--roots", str(tmp_path / "home"), "--json"]) == 0
    rows = json.loads(capsys.readouterr().out)
    assert rows == [{"device": "1-3", "key": "usb:1209:2323:272813EF@1-3", "manufacturer": "mjbots", "product": "fdcanusb",
                     "claims": [{"driver": "driver_fake", "strength": "strong", "how": "vid:pid + product string",
                                 "match": "usb:1209:2323"}]}]


def test_match_reads_a_recorded_device_folder_too(tmp_path, capsys):
    folder = write_attrs(tmp_path / "rec" / "fdcanusb-1-3", FDCANUSB)
    make_repo(tmp_path / "home")
    assert main(["match", str(folder), "--roots", str(tmp_path / "home"), "--json"]) == 0
    assert json.loads(capsys.readouterr().out)[0]["claims"][0]["driver"] == "driver_fake"


def test_check_exits_non_zero_on_red_and_zero_on_green(tmp_path, monkeypatch, capsys):
    good = make_repo(tmp_path / "a")
    bad = make_repo(tmp_path / "b", "driver_bad", toml=GOOD_TOML.replace("driver_fake", "driver_bad").replace(
        'manufacturer = "mjbots"\nproduct = "fdcanusb"\n', ""), plugged={})
    monkeypatch.setattr(registry, "read_discovery", lambda repo: None)
    monkeypatch.setattr(registry, "read_targets", lambda repo, targets: {})  # PEP 0006: tests/test_launcher.py probes it
    assert main(["check", str(good), "--roots", str(tmp_path / "a")]) == 0
    assert main(["check", str(bad), "--roots", str(tmp_path / "b")]) == 1
    assert "FAIL" in capsys.readouterr().out


def test_check_with_no_repo_checks_every_registered_driver(tmp_path, monkeypatch, capsys):
    make_repo(tmp_path)
    make_repo(tmp_path, "driver_empty", toml='schema = "robot-driver/2"\n', plugged={})
    monkeypatch.setattr(registry, "read_discovery", lambda repo: None)
    monkeypatch.setattr(registry, "read_targets", lambda repo, targets: {})  # PEP 0006: tests/test_launcher.py probes it
    assert main(["check", "--roots", str(tmp_path)]) == 1  # driver_empty's empty declaration is red
    out = capsys.readouterr().out
    assert "PASS driver_fake" in out and "FAIL driver_empty" in out


# ----- discovery is read in the driver's own env, passively ----------------------------------------------------------
def test_the_discovery_probe_reads_matches_and_strings_without_robot_msgs(tmp_path):
    site = tmp_path / "site"
    (site / "driver_fake").mkdir(parents=True)
    (site / "driver_fake" / "__init__.py").write_text("")
    (site / "driver_fake" / "discovery.py").write_text(textwrap.dedent("""
        MATCHES = ("usb:1209:2323", "can:pi3hat:1")
        MATCH_STRINGS = {"usb:1209:2323": ("fdcanusb",)}
    """))
    found = registry.probe_discovery([sys.executable], "driver_fake", extra_path=[site])
    assert found == {"patterns": ["usb:1209:2323", "can:pi3hat:1"], "strings": {"usb:1209:2323": ["fdcanusb"]}}


def test_the_discovery_probe_says_none_for_a_driver_with_no_matches(tmp_path):
    site = tmp_path / "site"
    (site / "driver_quiet").mkdir(parents=True)
    (site / "driver_quiet" / "__init__.py").write_text("")
    assert registry.probe_discovery([sys.executable], "driver_quiet", extra_path=[site]) is None


# ----- the ladder shows the replay as its own rung --------------------------------------------------------------------
def test_d_plug_is_a_rung_with_a_plain_title():
    assert "D-plug" in registry.RUNGS and registry.RUNG_TITLES["D-plug"] == "claims its device when plugged"
    assert "D-plug" not in registry.HARDWARE_RUNGS


def test_the_d_plug_cell_is_the_replay(tmp_path):
    repo = make_repo(tmp_path)
    declaration = next(d for d in discover([tmp_path]))
    assert registry.plug_cell(declaration, roots=[tmp_path]).status == "pass"
    write_attrs(repo / "tests" / "data" / "plugged" / "stranger-1-9", dict(FDCANUSB, product="CANable", manufacturer="x"))
    cell = registry.plug_cell(declaration, roots=[tmp_path])
    assert cell.status == "fail" and any("stranger-1-9" in reason for reason in cell.reasons)
    software = registry.Declaration(registry.ROOT, "ideal servo", ("servo",), "tests/test_stock_driver_ladder.py::TestIdealServo")
    assert registry.plug_cell(software, roots=[tmp_path]).status == "not declared"


# ----- [[driver.utility]]: reserved in schema 2, robot_models' Utility + needs_owner, type-checked when present --------
# WHY not a standard name (2026-12-11, the RobotDx device-pages contract): check_comms / reset / identify come from the
# contract (robot_drivers/contracts.json), so a TOML never repeats them; an owner-free utility names the module that runs it.
UTILITY = ('\n[[driver.utility]]\nname = "wiggle_all"\ntitle = "Wiggle all"\nsummary = "Wiggle the servo"\nside_effect = "moves"\n'
           'needs_owner = false\nmodule = "driver_fake.ownerless"\n')


def with_utility(text: str) -> str:
    return GOOD_TOML.replace("[[driver.match]]", text + "\n[[driver.match]]", 1)


def test_a_utility_list_is_optional_and_loads(tmp_path):
    make_repo(tmp_path, toml=with_utility(UTILITY))
    declaration = next(iter(discover([tmp_path])))
    assert declaration.utilities == (devices.Utility("wiggle_all", "Wiggle all", "Wiggle the servo", "moves", needs_owner=False,
                                                     module="driver_fake.ownerless"),)
    assert red(make_repo(tmp_path / "plain"), [tmp_path / "plain"]) == []  # absent is fine


@pytest.mark.parametrize("bad", [
    UTILITY.replace('name = "wiggle_all"\n', ""),                     # no name
    UTILITY.replace('title = "Wiggle all"\n', ""),                    # no title
    UTILITY.replace('"moves"', '"explodes"'),                          # side_effect outside robot_models' SIDE_EFFECTS
    UTILITY.replace("needs_owner = false", 'needs_owner = "no"'),      # needs_owner not a bool
    UTILITY.replace('summary = "Wiggle the servo"', "summary = 3"),    # summary not a str
    UTILITY + "owner = true\n",                                       # unknown field
    UTILITY.replace('name = "wiggle_all"', 'name = "identify"'),       # a standard name comes from the contract, never TOML
])
def test_a_misshapen_utility_is_red(tmp_path, bad):
    repo = make_repo(tmp_path, toml=with_utility(bad))
    problems = red(repo, [tmp_path])
    assert any("utility" in problem for problem in problems), problems


def test_needs_owner_defaults_to_true(tmp_path):
    make_repo(tmp_path, toml=with_utility('\n[[driver.utility]]\nname = "power_cycle"\ntitle = "Power cycle"\nsummary = "Power cycle it"\n'
                                          'side_effect = "interrupts"\n'))
    assert next(iter(discover([tmp_path]))).utilities[0].needs_owner is True


# ----- schema 2 additions for RobotDx's device pages (robot_drivers docs/peps/0007) ------------------------------------
# [[driver.match]] names the contract of the device row it claims (and the nodes an owner finds behind it); an owner-free
# [[driver.utility]] says whether the device must have no owner (exclusive), which node it targets and the module that runs it.
def with_match_fields(text: str) -> str:
    return GOOD_TOML.replace('product = "fdcanusb"\n', 'product = "fdcanusb"\n' + text, 1)


OWNERLESS = ('\n[[driver.utility]]\nname = "update_firmware"\ntitle = "Update firmware"\nsummary = "flash the latest firmware"\n'
             'side_effect = "changes"\nneeds_owner = false\nexclusive = true\ncontract = "servo"\n'
             'module = "driver_fake.ownerless"\n')


def test_a_match_names_its_contract_and_children(tmp_path):
    make_repo(tmp_path, toml=with_match_fields('contract = "can_bus"\nchildren = ["servo", "conveyor"]\n'))
    declaration = next(iter(discover([tmp_path])))
    fdcanusb, pi3hat = declaration.matches
    assert (fdcanusb.contract, fdcanusb.children) == ("can_bus", ("servo", "conveyor"))
    assert (pi3hat.contract, pi3hat.children) == ("servo", ())  # one part type: it is the default contract
    assert 'contract = "can_bus"' in fdcanusb.as_toml() and 'children = ["servo", "conveyor"]' in fdcanusb.as_toml()
    assert red(make_repo(tmp_path / "ok", toml=with_match_fields('contract = "can_bus"\nchildren = ["servo"]\n')),
               [tmp_path / "ok"]) == []


def test_match_contract_must_be_known(tmp_path):
    problems = red(make_repo(tmp_path, toml=with_match_fields('contract = "warp_drive"\n')), [tmp_path])
    assert any("warp_drive" in p and "contract" in p for p in problems), problems
    problems = red(make_repo(tmp_path / "num", toml=with_match_fields("contract = 3\n")), [tmp_path / "num"])
    assert any("contract" in p for p in problems), problems


def test_children_must_be_known(tmp_path):
    problems = red(make_repo(tmp_path, toml=with_match_fields('contract = "can_bus"\nchildren = ["servo", "flux"]\n')),
                   [tmp_path])
    assert any("flux" in p and "children" in p for p in problems), problems
    problems = red(make_repo(tmp_path / "str", toml=with_match_fields('children = "servo"\n')), [tmp_path / "str"])
    assert any("children" in p for p in problems), problems


def test_an_ownerless_utility_loads_every_field(tmp_path):
    repo = make_repo(tmp_path, toml=with_match_fields('contract = "can_bus"\nchildren = ["servo"]\n')
                     .replace("[[driver.match]]", OWNERLESS + "\n[[driver.match]]", 1))
    (utility,) = next(iter(discover([tmp_path]))).utilities
    assert (utility.exclusive, utility.contract, utility.module, utility.needs_owner) == (
        True, "servo", "driver_fake.ownerless", False)
    assert red(repo, [tmp_path]) == []


def test_exclusive_requires_not_needs_owner(tmp_path):
    bad = OWNERLESS.replace("needs_owner = false", "needs_owner = true")
    problems = red(make_repo(tmp_path, toml=with_utility(bad)), [tmp_path])
    assert any("exclusive" in p and "needs_owner" in p for p in problems), problems
    problems = red(make_repo(tmp_path / "type", toml=with_utility(OWNERLESS.replace("exclusive = true", 'exclusive = "yes"'))),
                   [tmp_path / "type"])
    assert any("exclusive" in p for p in problems), problems


def test_ownerless_requires_module(tmp_path):
    missing = OWNERLESS.replace('module = "driver_fake.ownerless"\n', "")
    problems = red(make_repo(tmp_path, toml=with_utility(missing)), [tmp_path])
    assert any("module" in p for p in problems), problems
    # declared, but it does not import in the driver's env: red, with the import error
    seen = []

    def broken(repo, names):
        seen.append(list(names))
        return {name: "ModuleNotFoundError: No module named 'driver_fake'" for name in names}

    problems = red(make_repo(tmp_path / "noimport", toml=with_utility(OWNERLESS)), [tmp_path / "noimport"], modules=broken)
    assert seen == [["driver_fake.ownerless"]]
    assert any("driver_fake.ownerless" in p and "ModuleNotFoundError" in p for p in problems), problems
    # a needs-owner utility runs in its owner: no module, nothing to import
    assert red(make_repo(tmp_path / "owned", toml=with_utility('\n[[driver.utility]]\nname = "power_cycle"\ntitle = "Power cycle"\n'
                                                                'summary = "Power cycle it"\nside_effect = "interrupts"\n')),
               [tmp_path / "owned"], modules=broken) == []


def test_a_utility_targets_a_known_node_of_its_driver(tmp_path):
    problems = red(make_repo(tmp_path, toml=with_utility(OWNERLESS.replace('contract = "servo"', 'contract = "flux"'))), [tmp_path])
    assert any("flux" in p for p in problems), problems
    # known, but nothing this driver claims (no match contract, no child): RobotDx would never offer it
    problems = red(make_repo(tmp_path / "far", toml=with_utility(OWNERLESS.replace('contract = "servo"', 'contract = "gpu"'))),
                   [tmp_path / "far"])
    assert any("gpu" in p for p in problems), problems


def test_the_module_probe_imports_in_a_sandboxed_interpreter(tmp_path):
    site = tmp_path / "site"
    (site / "driver_fake").mkdir(parents=True)
    (site / "driver_fake" / "__init__.py").write_text("")
    (site / "driver_fake" / "ownerless.py").write_text("VALUE = 1\n")
    (site / "driver_fake" / "broken.py").write_text("import not_a_module_anywhere\n")
    failures = registry.probe_modules([sys.executable], ["driver_fake.ownerless", "driver_fake.broken"], extra_path=[site])
    assert set(failures) == {"driver_fake.broken"} and "not_a_module_anywhere" in failures["driver_fake.broken"]


def test_contracts_verb_checks_and_writes_the_catalog(tmp_path, capsys):
    from robot_drivers import catalog

    assert main(["contracts", "--check"]) == 0
    stale = tmp_path / "contracts.json"
    stale.write_text('{"schema": "robot-drivers-contracts/1", "contracts": {}}\n')
    assert catalog.check(stale)
    assert main(["contracts", "--check", "--path", str(stale)]) == 1
    assert "robot-drivers contracts --write" in capsys.readouterr().out
    assert main(["contracts", "--write", "--path", str(stale)]) == 0
    assert catalog.check(stale) == [] and json.loads(stale.read_text()) == catalog.build()
