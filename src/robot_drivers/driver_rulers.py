"""The shared driver rulers, as pytest tests a driver inherits (docs/peps/0008). Imports pytest; the runtime never does.

In a driver package's tests (one file, nothing else)::

    from driver_moteus.spec import SPEC                      # a robot_drivers.driver_spec.DriverSpec
    from robot_drivers.driver_rulers import DriverRulers

    class TestMoteusRulers(DriverRulers):
        spec = SPEC

pytest then collects, for that driver:

- ``test_twin_conformance[<check>]``: every conformance check on the twin backend (n/a is a skip, never a pass);
- ``test_recorded_sessions_replay_identically``: each recorded real session in the bundle, replayed on a fresh twin,
  answers identically (accept / reject / clamp); a declared bundle that is on this machine but empty fails;
- ``test_a_doctored_recording_fails_the_replay``: the replay can say no;
- ``test_a_twin_that_ignores_commands_fails_conformance``: the mutant twin fails at least one check that acts
  (command, configure, reset, identify): a suite the mutant passes proves nothing;
- ``test_inner_model_conformance[<check>]`` and ``test_an_inner_model_that_ignores_commands_fails_conformance``: the
  same two on the inner seam (the physics model behind the twin, JOINT_MODEL / CAMERA_MODEL, docs/peps/0011) when the
  spec declares ``inner``; skipped otherwise;
- the D-ladder (``robot_drivers.ladder``): ``test_the_twin_runs_on_the_standard_model`` (every driver has a twin backend
  on its part type's standard robot_models model: no ``inner`` for a servo or a camera is a FAIL), ``test_d1_*`` (the
  message round trip, when the spec declares ``messages``), ``test_d3_like_keras_component`` (the twin inside its
  type's like_keras component, ``robot_drivers.component``), ``test_d4_robotdx`` (RobotDx's component subscriber reads that
  component through its exposed like_keras ports and every field of the type's page fills), and D0, which runs the driver's
  examples/00_vendor_only.py on its plugged devices only when ROBOT_DRIVERS_HARDWARE=1 (``robot_drivers.vendor_only``).

WHY a base class and not an auto-loaded plugin: nothing runs in a package that did not ask for it, and the driver's
own file names its spec in one line. The oracle for the replay is the device's recorded replies, never the twin's code.
"""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
from types import ModuleType
from typing import ClassVar

import pytest

from robot_drivers.conformance import NotApplicable, checks, run_case
from robot_drivers.driver_spec import INNER_SEAMS, DriverSpec
from robot_drivers.ladder import LEVEL, lossy, missing_messages, model_is_standard, round_trip_mismatches

# RobotDx (io-diagnostics) on this machine: D4 runs its component subscriber, the one way RobotDx reaches a part.
ROBOTDX_ROOT = Path(os.environ.get("ROBOTDX_ROOT", "/home/bam/io-diagnostics"))


def robotdx_subscriber() -> ModuleType:
    """io-diagnostics' plugins/component_subscriber.py, loaded by path (it is a script RobotDx runs, not a package to depend on);
    a skip naming ROBOTDX_ROOT where RobotDx is not on this machine (CI)."""

    script = ROBOTDX_ROOT / "plugins" / "component_subscriber.py"
    if not script.is_file():
        pytest.skip(f"D4 runs RobotDx's component subscriber: {script} is not on this machine (set ROBOTDX_ROOT)")
    spec = importlib.util.spec_from_file_location("robotdx_component_subscriber", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# The checks that act on a part: a twin that ignores its commands must fail at least one of them.
ACTING_CHECKS = frozenset({"command", "configure", "configure_refuses", "reset", "identify"})


class DriverRulers:
    """Inherit and set ``spec``; every ``test_*`` here runs against it."""

    spec: ClassVar[DriverSpec]

    @pytest.mark.parametrize("check", checks(None), ids=lambda check: check.name)
    def test_twin_conformance(self, check):
        try:
            check.fn(self.spec.case())
        except NotApplicable as why:
            pytest.skip(f"n/a: {why}")

    def test_recorded_sessions_replay_identically(self):
        if self.spec.replay_bundle is None:
            pytest.skip(f"{self.spec.name}: no replay bundle declared yet")
        if not self.spec.replay_bundle.is_dir():
            pytest.skip(f"{self.spec.name}: the replay bundle {self.spec.replay_bundle} is not on this machine")
        sessions = self.spec.sessions()
        assert sessions, f"{self.spec.replay_bundle} holds no {self.spec.session_glob}: record a real session first"
        failures = {path.name: mismatches for path in sessions if (mismatches := self.spec.replay_one(path))}
        assert not failures, "\n".join(f"{name}: {'; '.join(map(str, found))}" for name, found in failures.items())

    def test_a_doctored_recording_fails_the_replay(self):
        if self.spec.doctored_replay is None and not self.spec.sessions():
            pytest.skip(f"{self.spec.name}: no recorded session to doctor and no doctored_replay given")
        assert self.spec.replay_doctored(), "a doctored recording replayed clean: the replay cannot say no"

    @pytest.mark.parametrize("check", checks(None), ids=lambda check: check.name)
    def test_inner_model_conformance(self, check):
        case = self.spec.inner_case()
        if case is None:
            pytest.skip(f"{self.spec.name}: no inner seam declared (DriverSpec.inner)")
        try:
            check.fn(case)
        except NotApplicable as why:
            pytest.skip(f"n/a: {why}")

    def test_an_inner_model_that_ignores_commands_fails_conformance(self):
        case = self.spec.inner_case()
        if case is None:
            pytest.skip(f"{self.spec.name}: no inner seam declared (DriverSpec.inner)")
        mutant = type(case)(f"{case.name} ignoring commands", case.contract, make=self.spec.inner_mutant,
                            change=case.change, refused=case.refused)
        failed = {outcome.check for outcome in run_case(mutant) if outcome.result == "fail"}
        assert failed & ACTING_CHECKS, (
            f"the inner model made to ignore its commands still passes every acting check {sorted(ACTING_CHECKS)}")

    def test_a_twin_that_ignores_commands_fails_conformance(self):
        case = self.spec.case()
        mutant = type(case)(f"{case.name} ignoring commands", case.contract, make=self.spec.mutant,
                            change=case.change, refused=case.refused)
        failed = {outcome.check for outcome in run_case(mutant) if outcome.result == "fail"}
        assert failed & ACTING_CHECKS, (
            f"the twin made to ignore its commands still passes every acting check {sorted(ACTING_CHECKS)}: "
            "the conformance suite cannot tell a twin that works from one that does not")


    # ---------------------------------------------------------------- the D-ladder (robot_drivers.ladder)

    def test_d0_vendor_only(self, request):
        # WHY the same cell as the gate's (robot_drivers.vendor_only): run by hand with ROBOT_DRIVERS_HARDWARE=1 outside the
        # no-device sandbox, this runs the driver's examples/00_vendor_only.py on each device it claims that is plugged in
        # and fails on a non-zero exit; anywhere else (CI, the docs build, the gate's sandboxed pytest) it skips and says why.
        from robot_drivers import registry, vendor_only  # noqa: PLC0415

        if not vendor_only.enabled_by_env():
            pytest.skip(f"D0 ({LEVEL['D0'].what}) needs the device: opt in with {vendor_only.ENV}=1 ({LEVEL['D0'].ruler})")
        repo = next((folder for folder in Path(request.path).resolve().parents
                     if (folder / registry.DECLARATION).is_file()), None)
        declaration = next((d for d in registry.load(repo) if d.name == self.spec.name), None) if repo else None
        if declaration is None:
            pytest.skip(f"D0: no robot-driver.toml declares {self.spec.name} above {request.path}")
        cell = vendor_only.cell(declaration, enabled=True)
        if cell.status in ("skip", "not declared"):
            pytest.skip(f"D0: {'; '.join(cell.reasons)}")
        assert cell.status == "pass", "\n".join(cell.reasons)

    def test_the_twin_runs_on_the_standard_model(self):
        # WHY a FAIL, not a skip (Zach, 2026-12-10): every robot driver MUST have a twin backend, and that twin always
        # runs on the standard robot_models model of its part type (SERVO -> JOINT_MODEL, CAMERA -> CAMERA_MODEL).
        standard = INNER_SEAMS.get(self.spec.contract.part_type)
        if standard is None:
            pytest.skip(f"robot_models defines no standard inner model for a {self.spec.contract.key!r} part yet")
        assert self.spec.inner is not None, (
            f"{self.spec.name}: declare DriverSpec.inner, the {standard.key} part the twin pushes on "
            f"(the standard robot_models model of a {self.spec.contract.part_type})")
        assert self.spec.inner_contract is standard, (
            f"{self.spec.name}: the twin's inner seam is {self.spec.inner_contract.key}, not the standard {standard.key}")
        why = model_is_standard(self.spec.inner())
        assert why is None, f"{self.spec.name}: {why}"

    def test_d1_messages_round_trip(self):
        codec = self._codec()
        mismatches = round_trip_mismatches(codec)
        assert not mismatches, "\n".join(mismatches)

    def test_d1_covers_the_standard_messages(self):
        missing = missing_messages(self._codec(), self.spec.contract)
        assert not missing, f"{self.spec.name}: no D1 sample of {', '.join(missing)} ({self.spec.contract.key}'s standard messages)"

    def test_d1_a_lossy_codec_fails(self):
        assert round_trip_mismatches(lossy(self._codec())), "a codec that loses every field passed: the round trip cannot say no"

    def test_d3_like_keras_component(self):
        pytest.importorskip("robot_components", reason="D3 needs robot_components: pip install 'robot-drivers[component]'")
        from robot_drivers.component import check_component  # noqa: PLC0415

        check_component(self.spec.twin(), self.spec.contract)

    def test_d4_robotdx(self):
        # WHY RobotDx's own subscriber and no copy of it here (Zach, 2026-12-11: "from now on robotdx should only communicate to
        # component via like keras component"): D4 is judged by the code RobotDx runs, reading the twin's component through its
        # exposed like_keras ports only, and every field the type's page names must fill.
        pytest.importorskip("robot_components", reason="D4 reads the driver through its like_keras component (robot_drivers[component])")
        subscriber = robotdx_subscriber()
        from robot_drivers.component import COMPONENT_CLASS, component  # noqa: PLC0415

        contract = self.spec.contract
        assert contract.key in COMPONENT_CLASS, (
            f"{self.spec.name}: robot_components has no component for {contract.key!r}, so RobotDx has no way to it "
            "(it talks to a part only through its like_keras component): add one, then name it in robot_drivers.component")
        got, missing, address = subscriber.read_component(component(self.spec.twin(), contract), name="d4")
        assert not missing, f"{self.spec.name}: ports RobotDx subscribed to sent nothing: {missing}"
        lines = subscriber.records_for("part", self.spec.name, contract.key, got, missing, source="d4", period_s=1.0, address=address)
        statuses = [line for line in lines if line["record"] == "status"]
        assert [line["level"] for line in statuses] == ["ok"], f"{self.spec.name}: the component's diagnostics: {statuses}"
        readings = [line for line in lines if line["record"] == "reading"]
        assert len(readings) == 1 and readings[0]["page"] == contract.key, lines
        page = subscriber.page_json(contract)
        assert page is not None, f"{contract.key} has no page: RobotDx has nothing to fill"
        empty = subscriber.empty_fields(page, readings[0], subscriber.optional_fields(contract))
        assert not empty, f"{self.spec.name}: RobotDx's {contract.key} page leaves these empty: {empty}"
        # the fill check can say no: the same reading with its state gone fails it
        assert subscriber.empty_fields(page, {**readings[0], "value": {}}), "an empty state filled the page: D4 cannot say no"

    def _codec(self):
        if getattr(self.spec, "software_only", None):
            # WHY a skip that names it, never a pass: a driver with no vendor layer has nothing for D1 to round-trip.
            pytest.skip(f"D1 does not apply to {self.spec.name}: {self.spec.software_only}")
        if getattr(self.spec, "messages", None) is None:
            pytest.skip(f"{self.spec.name}: no D1 codec declared yet (DriverSpec.messages, a ladder.MessageCodec)")
        return self.spec.messages


__all__ = ["ACTING_CHECKS", "DriverRulers"]
