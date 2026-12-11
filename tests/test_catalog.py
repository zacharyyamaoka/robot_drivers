"""The contract catalog: every robot_drivers contract's page and standard utilities as one generated JSON file that ships in
the wheel, so RobotDx can show a device's page before any owner runs, reading a file with `json` and importing nothing
(robot_drivers docs/peps/0007; the io-monitor RobotDx device-pages contract, 2026-12-11).

    uv run --project /home/bam/robot_drivers --group dev pytest /home/bam/robot_drivers/tests/test_catalog.py -q

Acceptance rulers, frozen before the code they judge: the implementer never edits them.
"""

from __future__ import annotations

import dataclasses
import json
import shutil
import subprocess
import zipfile
from pathlib import Path

import pytest

from robot_drivers import COMPUTE, CONTRACTS, SERVO, catalog
from robot_drivers.page import page_json

pytestmark = pytest.mark.ruler

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = Path(__file__).with_name("data") / "compute_page.driver_computer.json"
"""`driver_computer.pages.page_json(COMPUTE.page, COMPUTE)` as driver_computer 2047ce7 printed it, in its own env. Regenerate:
`/home/bam/driver_computer/.venv/bin/python -I -c "import json; from driver_computer.pages import page_json;
from robot_models.interfaces.compute import COMPUTE; print(json.dumps(page_json(COMPUTE.page, COMPUTE), indent=1))"`."""
UTILITY_KEYS = ("name", "title", "summary", "side_effect")


def test_catalog_matches_generated():
    committed = json.loads(catalog.PATH.read_text(encoding="utf-8"))
    assert committed == catalog.build(), "contracts.json is stale: run `robot-drivers contracts --write`"
    assert catalog.check() == []
    assert committed["schema"] == "robot-drivers-contracts/1"
    assert set(committed["contracts"]) == set(CONTRACTS)


def test_every_contract_utility_resolves_full_fields():
    built = catalog.build()["contracts"]
    for key, contract in CONTRACTS.items():
        entry = built[key]
        assert (entry["key"], entry["part_type"], entry["kind"]) == (key, contract.part_type, contract.kind)
        assert [u["name"] for u in entry["utilities"]] == list(contract.utilities), key
        for utility in entry["utilities"]:
            assert tuple(utility) == UTILITY_KEYS, (key, utility)
            assert all(isinstance(utility[k], str) and utility[k].strip() for k in UTILITY_KEYS), (key, utility)
    servo = {u["name"]: u for u in built["servo"]["utilities"]}
    assert servo["identify"]["side_effect"] == "moves"
    assert servo["check_comms"]["title"] == "Check communication"
    # a contract naming a utility its module does not define is red, never a silent gap
    broken = dataclasses.replace(SERVO, utilities=(*SERVO.utilities, "no_such_utility"))
    with pytest.raises(ValueError, match="no_such_utility"):
        catalog.contract_entry(broken)


def test_page_json_equals_driver_computer_copy():
    golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
    assert page_json(COMPUTE.page, COMPUTE) == golden
    assert catalog.build()["contracts"]["compute"]["page"] == golden


def test_catalog_ships_in_wheel(tmp_path):
    uv = shutil.which("uv")
    if uv is None:
        pytest.skip("uv is not on PATH: cannot build the wheel")
    done = subprocess.run([uv, "build", "--wheel", "--out-dir", str(tmp_path), str(ROOT)], capture_output=True, text=True,
                          stdin=subprocess.DEVNULL, check=False, timeout=600)
    assert done.returncode == 0, done.stderr[-2000:]
    (wheel,) = tmp_path.glob("robot_drivers-*.whl")
    with zipfile.ZipFile(wheel) as archive:
        assert "robot_drivers/contracts.json" in archive.namelist()
        shipped = json.loads(archive.read("robot_drivers/contracts.json"))
    assert shipped == catalog.build()
