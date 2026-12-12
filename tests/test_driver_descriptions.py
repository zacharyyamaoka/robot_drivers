"""A driver type's contract is its description: the protocol serialized as plain data (Zach, 2026-12-11: the Contract is
"just serializing the protocol as raw data"). `describe(protocol) -> DriverDescription`; the catalog file is
`driver_descriptions.json`, and the old `contracts.json` name and `Contract` import keep working.

Acceptance rulers, written red before the code they judge."""

from __future__ import annotations

import json
import warnings

import pytest
from robot_models.interfaces.core import Contract

import robot_drivers
from robot_drivers import CONTRACTS, GenericServoDriver, ServoDriver, catalog
from robot_drivers.registry import main


def test_describe_returns_the_protocols_description():
    from robot_drivers import DriverDescription, describe

    description = describe(ServoDriver)
    assert isinstance(description, DriverDescription)
    assert description is ServoDriver.__contract__
    assert (description.part_type, description.protocol, description.utilities) == (
        "servo", ServoDriver, ("check_comms", "reboot", "identify"))


def test_driver_description_is_robot_models_contract_under_its_new_name():
    from robot_drivers import DriverDescription

    assert DriverDescription is Contract  # WHY not a new class: robot_models keeps the record; renaming it is cross-repo


def test_describe_refuses_what_is_not_a_driver_type():
    from robot_drivers import describe

    with pytest.raises(TypeError, match="driver_type"):
        describe(GenericServoDriver)


def test_every_description_by_key():
    assert robot_drivers.DRIVER_DESCRIPTIONS is CONTRACTS


def test_contract_still_imports_with_a_warning_naming_driver_description():
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        from robot_drivers import Contract as Old  # noqa: N813
    assert Old is Contract
    assert any("DriverDescription" in str(w.message) and w.category is DeprecationWarning for w in caught)


def test_the_catalog_is_driver_descriptions_json_and_the_old_name_still_reads():
    assert catalog.PATH.name == "driver_descriptions.json"
    assert catalog.LEGACY_PATH.name == "contracts.json"
    assert catalog.LEGACY_PATH.parent == catalog.PATH.parent
    new = json.loads(catalog.PATH.read_text(encoding="utf-8"))
    old = json.loads(catalog.LEGACY_PATH.read_text(encoding="utf-8"))
    assert new == old == catalog.build()
    # WHY the schema keeps its name: RobotDx (io-monitor io_facts/contract_catalog.py) gates on it
    assert new["schema"] == "robot-drivers-contracts/1"


def test_check_flags_a_legacy_file_that_drifted(tmp_path):
    path = tmp_path / "driver_descriptions.json"
    assert catalog.write(path) is True
    legacy = tmp_path / "contracts.json"
    assert legacy.is_file() and json.loads(legacy.read_text()) == catalog.build()
    assert catalog.check(path) == []
    legacy.unlink()
    legacy.write_text("{}")
    assert any("contracts.json" in problem for problem in catalog.check(path))


def test_cli_descriptions_and_the_old_contracts_command_both_check(capsys):
    assert main(["descriptions", "--check"]) == 0
    assert "driver_descriptions.json" in capsys.readouterr().out
    assert main(["contracts", "--check"]) == 0
