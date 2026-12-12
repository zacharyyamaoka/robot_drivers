"""robot_drivers.driver_rulers: the shared D2+ rulers a driver inherits through its DriverSpec (PEP 0008).

Each scenario writes a driver's one-file test (a DriverSpec + ``class Test...(DriverRulers)``), runs it in a child
pytest, and reads the outcome per test. Green on a good twin (a servo and an RGBD camera); and held red where it must
be: a twin that does not move, a twin whose replies differ from the recording, a mutation that breaks nothing, a
doctored replay that passes.
"""

from __future__ import annotations

import json
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from robot_drivers import CAMERA_RGBD, SERVO, IdealCamera, IdealServo
from robot_drivers.driver_spec import DriverSpec, IgnoringCommands, ignore_step
from robot_drivers.replay import (
    Exchange,
    doctored,
    load_session,
    record_session,
    replay_session,
    standard_probe,
    write_session,
)


def _record(bundle: Path, part, name: str = "real-session.jsonl") -> Path:
    bundle.mkdir(parents=True, exist_ok=True)
    return write_session(bundle / name, record_session(part, standard_probe(part)), {"device": "recorded"})


def _run(tmp_path: Path, body: str) -> dict[str, str]:
    """Run a driver's ruler file in a child pytest; {test id: outcome}."""
    test_file = tmp_path / "test_driver_rulers_case.py"
    test_file.write_text(textwrap.dedent(body), encoding="utf-8")
    report = tmp_path / "report.json"
    plugin = tmp_path / "outcomes_plugin.py"
    plugin.write_text(textwrap.dedent(f"""
        import json
        OUTCOMES = {{}}
        def pytest_runtest_logreport(report):
            if report.when == "call" or report.outcome != "passed":
                OUTCOMES[report.nodeid.split("::", 1)[1]] = report.outcome
        def pytest_sessionfinish(session):
            open({str(report)!r}, "w").write(json.dumps(OUTCOMES))
    """), encoding="utf-8")
    subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-p", "outcomes_plugin",
                    str(test_file)], cwd=tmp_path, env={**__import__("os").environ, "PYTHONPATH": __import__("os").pathsep.join(filter(None, [str(tmp_path), __import__("os").environ.get("PYTHONPATH")]))},
                   capture_output=True, text=True, timeout=300)
    return json.loads(report.read_text())


GOOD_SERVO = """
    from pathlib import Path
    from robot_drivers import SERVO, IdealServo
    from robot_drivers.driver_rulers import DriverRulers
    from robot_drivers.driver_spec import DriverSpec
    from robot_drivers.generic_spec import rigid_hinge

    # WHY inner (Zach, 2026-12-10; robot_drivers docs/peps/0002): a good twin declares the standard model it runs on.
    class TestIdealServoRulers(DriverRulers):
        spec = DriverSpec(name="ideal servo", contract=SERVO, parts={{"twin": lambda: IdealServo("hinge")}},
                          replay_bundle=Path({bundle!r}), inner=rigid_hinge)
"""


def test_a_good_servo_twin_passes_every_ruler(tmp_path):
    _record(tmp_path / "bundle", IdealServo("hinge"))
    outcomes = _run(tmp_path, GOOD_SERVO.format(bundle=str(tmp_path / "bundle")))
    assert outcomes["TestIdealServoRulers::test_twin_conformance[command]"] == "passed"
    assert outcomes["TestIdealServoRulers::test_recorded_sessions_replay_identically"] == "passed"
    assert outcomes["TestIdealServoRulers::test_a_doctored_recording_fails_the_replay"] == "passed"
    assert outcomes["TestIdealServoRulers::test_a_twin_that_ignores_commands_fails_conformance"] == "passed"
    assert "failed" not in outcomes.values(), outcomes


def test_a_good_rgbd_camera_twin_passes_every_ruler(tmp_path):
    _record(tmp_path / "bundle", IdealCamera("wrist", "rgbd"))
    outcomes = _run(tmp_path, f"""
        from pathlib import Path
        from robot_drivers import CAMERA_RGBD, IdealCamera
        from robot_drivers.driver_rulers import DriverRulers
        from robot_drivers.driver_spec import DriverSpec
        from robot_drivers.generic_spec import ideal_lens

        class TestIdealCameraRulers(DriverRulers):
            spec = DriverSpec(name="ideal rgbd", contract=CAMERA_RGBD,
                              parts={{"twin": lambda: IdealCamera("wrist", "rgbd")}}, replay_bundle=Path({str(tmp_path / "bundle")!r}),
                              inner=ideal_lens)
    """)
    assert outcomes["TestIdealCameraRulers::test_twin_conformance[read]"] == "passed"
    assert outcomes["TestIdealCameraRulers::test_twin_conformance[command]"] == "skipped"  # a sensor takes none
    assert outcomes["TestIdealCameraRulers::test_a_twin_that_ignores_commands_fails_conformance"] == "passed"
    # WHY no failure at all (2026-12-11): the old D4 (now robot_components' C2) failed here until like_keras' wire kept an Image's dtype and shape (its CONTRACT
    # §15 A76) and RobotDx joined an RGBD component's depth port back into the frame the page reads.
    failed = {name for name, outcome in outcomes.items() if outcome == "failed"}
    assert not failed, outcomes


def test_a_twin_that_does_not_move_fails_conformance(tmp_path):
    _record(tmp_path / "bundle", IdealServo("hinge"))
    outcomes = _run(tmp_path, GOOD_SERVO.format(bundle=str(tmp_path / "bundle")).replace(
        'lambda: IdealServo("hinge")', 'lambda: __import__("robot_drivers.driver_spec", '
        'fromlist=["IgnoringCommands"]).IgnoringCommands(IdealServo("hinge"))'))
    assert outcomes["TestIdealServoRulers::test_twin_conformance[command]"] == "failed"
    assert outcomes["TestIdealServoRulers::test_twin_conformance[configure]"] == "failed"


def test_a_twin_that_answers_differently_from_the_recording_fails_the_replay(tmp_path):
    _record(tmp_path / "bundle", IdealServo("hinge", effort_limit=10.0))  # the real board refuses 4e6 N.m ...
    outcomes = _run(tmp_path, GOOD_SERVO.format(bundle=str(tmp_path / "bundle")).replace(
        'IdealServo("hinge")', 'IdealServo("hinge", effort_limit=1e9)'))  # ... this twin accepts it
    assert outcomes["TestIdealServoRulers::test_recorded_sessions_replay_identically"] == "failed"


def test_a_mutation_that_breaks_nothing_fails_the_mutant_ruler(tmp_path):
    outcomes = _run(tmp_path, """
        from robot_drivers import SERVO, IdealServo
        from robot_drivers.driver_rulers import DriverRulers
        from robot_drivers.driver_spec import DriverSpec

        class TestIdealServoRulers(DriverRulers):
            spec = DriverSpec(name="ideal servo", contract=SERVO, parts={"twin": lambda: IdealServo("hinge")},
                              mutate_twin=lambda part: None, doctored_replay=lambda: [])
    """)
    assert outcomes["TestIdealServoRulers::test_a_twin_that_ignores_commands_fails_conformance"] == "failed"
    assert outcomes["TestIdealServoRulers::test_a_doctored_recording_fails_the_replay"] == "failed"
    assert outcomes["TestIdealServoRulers::test_recorded_sessions_replay_identically"] == "skipped"  # no bundle yet


def test_an_empty_bundle_on_this_machine_fails_and_a_missing_one_skips(tmp_path):
    (tmp_path / "empty").mkdir()
    empty = _run(tmp_path, GOOD_SERVO.format(bundle=str(tmp_path / "empty")))
    assert empty["TestIdealServoRulers::test_recorded_sessions_replay_identically"] == "failed"
    missing = _run(tmp_path, GOOD_SERVO.format(bundle=str(tmp_path / "not-mounted")))
    assert missing["TestIdealServoRulers::test_recorded_sessions_replay_identically"] == "skipped"


INNER_SERVO = """
    from robot_drivers import SERVO, IdealServo
    from robot_drivers.driver_rulers import DriverRulers
    from robot_drivers.driver_spec import DriverSpec
    from robot_models.interfaces.joint_model import joint_model_part
    from robot_models.joint_model import RigidJointModel

    class TestInnerRulers(DriverRulers):
        spec = DriverSpec(name="servo with its model", contract=SERVO, parts={"twin": lambda: IdealServo("hinge")},
                          inner=lambda: joint_model_part(RigidJointModel(), name="hinge"), doctored_replay=lambda: [1])
"""


def test_a_driver_that_declares_its_inner_seam_gets_the_rulers_there_too(tmp_path):
    outcomes = _run(tmp_path, INNER_SERVO)
    assert outcomes["TestInnerRulers::test_inner_model_conformance[command]"] == "passed"
    assert outcomes["TestInnerRulers::test_inner_model_conformance[reset]"] == "passed"
    assert outcomes["TestInnerRulers::test_an_inner_model_that_ignores_commands_fails_conformance"] == "passed"
    assert "failed" not in outcomes.values(), outcomes


def test_an_inner_model_that_does_not_move_fails_the_inner_rulers(tmp_path):
    outcomes = _run(tmp_path, INNER_SERVO.replace(
        'inner=lambda: joint_model_part(RigidJointModel(), name="hinge")',
        'inner=lambda: __import__("robot_drivers.driver_spec", fromlist=["IgnoringCommands"])'
        '.IgnoringCommands(joint_model_part(RigidJointModel(), name="hinge"))'))
    assert outcomes["TestInnerRulers::test_inner_model_conformance[command]"] == "failed"


def test_a_driver_without_an_inner_seam_skips_the_inner_rulers_and_fails_the_standard_model(tmp_path):
    # WHY a fail as well since 2026-12-10 (Zach: every driver's twin runs on its type's standard robot_models model,
    # robot_drivers docs/peps/0002): a servo with no inner seam has nothing to show its twin runs on JOINT_MODEL.
    outcomes = _run(tmp_path, GOOD_SERVO.format(bundle=str(tmp_path / "not-mounted")).replace(", inner=rigid_hinge", ""))
    assert outcomes["TestIdealServoRulers::test_inner_model_conformance[command]"] == "skipped"
    assert outcomes["TestIdealServoRulers::test_an_inner_model_that_ignores_commands_fails_conformance"] == "skipped"
    assert outcomes["TestIdealServoRulers::test_the_twin_runs_on_the_standard_model"] == "failed"


def test_the_inner_contract_follows_the_outside_and_an_unknown_one_must_be_named():
    from robot_drivers import CAMERA_RGB, GRIPPER
    from robot_models.interfaces.camera_model import CAMERA_MODEL
    from robot_models.interfaces.joint_model import JOINT_MODEL

    assert DriverSpec("s", SERVO, {"twin": IdealServo}, inner=lambda: None).inner_contract is JOINT_MODEL
    assert DriverSpec("c", CAMERA_RGB, {"twin": IdealServo}, inner=lambda: None).inner_contract is CAMERA_MODEL
    assert DriverSpec("s", SERVO, {"twin": IdealServo}).inner_case() is None
    with pytest.raises(ValueError, match="inner_contract"):
        DriverSpec("g", GRIPPER, {"twin": IdealServo}, inner=lambda: None)


# --- the parts the rulers are built from, directly -------------------------------------------------------------


def test_the_outside_session_records_accept_reject_and_reset_and_round_trips_a_file(tmp_path):
    servo = IdealServo("hinge")
    recorded = record_session(servo, standard_probe(servo))
    assert recorded[1].reply["settings"]["max_effort"] == 2.0  # accepted: half of 4.0, read back as set
    assert recorded[3].reply == {"error": "ValueError"}  # refused: 4e6 N.m over the 10 N.m limit
    assert recorded[4].reply["settings"]["max_effort"] == 2.0  # a refusal changes nothing
    path = write_session(tmp_path / "s.jsonl", recorded, {"device": "x"})
    header, loaded = load_session(path)
    assert header["device"] == "x" and loaded == recorded
    assert replay_session(loaded, IdealServo("hinge")) == []
    assert [m.index for m in replay_session(doctored(loaded), IdealServo("hinge"))] == [1]


def test_ignore_step_replaces_the_named_firmware_method_and_a_spec_needs_a_twin():
    class Firmware:
        def step(self, torque):
            raise AssertionError("must not run")

    class Part:
        firmware = Firmware()

    part = Part()
    ignore_step("firmware.step")(part)
    assert part.firmware.step(1.0) is None
    with pytest.raises(AttributeError, match="nope"):
        ignore_step("firmware.nope")(part)
    with pytest.raises(ValueError, match="twin"):
        DriverSpec(name="x", contract=SERVO, parts={"real": lambda: IdealServo("hinge")})
    assert isinstance(DriverSpec(name="x", contract=CAMERA_RGBD, parts={"twin": lambda: IdealCamera("w", "rgbd")})
                      .mutant(), IgnoringCommands)
    assert Exchange("settings").to_dict() == {"op": "settings", "reply": {}}


# --- a twin must move its own model (Zach, 2026-12-12) ---------------------------------------------------------------


def test_a_twin_that_moves_its_model_passes_and_a_decoy_model_fails_the_model_ruler(tmp_path):
    # WHY a child run: the ruler and its mutant are DriverRulers tests a driver inherits, judged as a driver repo sees them.
    outcomes = _run(tmp_path, """
        from robot_drivers.driver_rulers import DriverRulers
        from robot_drivers.driver_spec import UnusedModel
        from robot_drivers.generic_spec import CAMERA_SPEC, SERVO_SPEC
        import dataclasses

        class TestServo(DriverRulers):
            spec = SERVO_SPEC

        class TestCamera(DriverRulers):
            spec = CAMERA_SPEC

        class TestDecoyServo(DriverRulers):
            spec = dataclasses.replace(SERVO_SPEC, name="decoy servo", parts={"twin": SERVO_SPEC.model_mutant})
    """)
    for twin in ("TestServo", "TestCamera"):
        assert outcomes[f"{twin}::test_the_twin_moves_its_model"] == "passed"
        assert outcomes[f"{twin}::test_a_twin_whose_model_is_a_decoy_fails_the_model_ruler"] == "passed"
    assert outcomes["TestDecoyServo::test_the_twin_moves_its_model"] == "failed"
    assert outcomes["TestDecoyServo::test_the_twin_runs_on_the_standard_model"] == "passed"  # declared standard ...
    assert outcomes["TestDecoyServo::test_twin_conformance[command]"] == "passed"  # ... and the outside tracks


def test_a_part_type_with_no_twin_protocol_skips_the_model_ruler(tmp_path):
    outcomes = _run(tmp_path, """
        from robot_drivers import GRIPPER, GenericGripperDriver
        from robot_drivers.driver_rulers import DriverRulers
        from robot_drivers.driver_spec import DriverSpec

        class TestGripper(DriverRulers):
            spec = DriverSpec(name="gripper", contract=GRIPPER, parts={"twin": lambda: GenericGripperDriver("claw")})
    """)
    assert outcomes["TestGripper::test_the_twin_moves_its_model"] == "skipped"
    assert outcomes["TestGripper::test_a_twin_whose_model_is_a_decoy_fails_the_model_ruler"] == "skipped"
