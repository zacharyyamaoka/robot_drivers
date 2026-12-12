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
  (command, configure, reset (the reboot check), identify): a suite the mutant passes proves nothing;
- ``test_inner_model_conformance[<check>]`` and ``test_an_inner_model_that_ignores_commands_fails_conformance``: the
  same two on the inner seam (the physics model behind the twin, JOINT_MODEL / CAMERA_MODEL, docs/peps/0011) when the
  spec declares ``inner``; skipped otherwise;
- the D-ladder (``robot_drivers.ladder``): ``test_the_twin_runs_on_the_standard_model`` (every driver has a twin backend
  on its part type's standard robot_models model: no ``inner`` for a servo or a camera is a FAIL), ``test_d1_*`` (the
  message round trip, when the spec declares ``messages``), ``test_d3_protocol`` (the twin satisfies its part type's
  Protocol, ``robot_drivers.ladder.check_protocol``: the last driver rung), and D0, which runs the driver's
  examples/00_vendor_only.py on its plugged devices only when ROBOT_DRIVERS_HARDWARE=1 (``robot_drivers.vendor_only``).
  ``test_the_twin_moves_its_model`` (D2-twin, 2026-12-12): commanded through the outside, the model INSIDE the running
  twin is what moves and ``read()`` reads it; its mutant ``test_a_twin_whose_model_is_a_decoy_fails_the_model_ruler``
  (``DriverSpec.model_mutant``: a standard model shown, a private one used) must fail it.
  The component rungs (the twin inside its like_keras component, RobotDx filling every tab) are robot_components'
  C0-C2 (``robot_components.ladder.ComponentRulers``) since 2026-12-11: the driver ladder ends at the Protocol.

WHY a base class and not an auto-loaded plugin: nothing runs in a package that did not ask for it, and the driver's
own file names its spec in one line. The oracle for the replay is the device's recorded replies, never the twin's code.
"""

from __future__ import annotations

from pathlib import Path
from typing import ClassVar

import pytest

from robot_drivers.conformance import Case, NotApplicable, NotATwin, check_twin_model, checks, run_case
from robot_drivers.driver_spec import INNER_SEAMS, DriverSpec
from robot_drivers.ladder import LEVEL, check_protocol, lossy, missing_messages, model_is_standard, round_trip_mismatches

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

    # WHY (2026-12-12, Zach): a twin must move its own model — declaring a standard one is not using it. "go move the
    # driver to x position, and then we can check that it's able to move the thing to that position."
    def test_the_twin_moves_its_model(self):
        """Command the twin through its outside (a 5.7 deg servo step, a doubled camera exposure); the robot_models
        model INSIDE the running twin (`twin.model`, read through the inner contract) must be what moved, and `read()`
        must read it. `test_the_twin_runs_on_the_standard_model` judges the declared model; this one the used one."""
        try:
            check_twin_model(self.spec.case())
        except NotATwin as why:
            if self.spec.inner is None:
                pytest.skip(f"{self.spec.name}: no inner seam declared (DriverSpec.inner): {why}")
            pytest.fail(f"{self.spec.name} declares its inner model but its twin does not show it: {why}")
        except NotApplicable as why:
            pytest.skip(f"n/a: {why}")

    def test_a_twin_whose_model_is_a_decoy_fails_the_model_ruler(self):
        """The mutant (`DriverSpec.model_mutant`): a standard model as `model`, the outside answered by the twin's own
        private one. `test_the_twin_moves_its_model` must say no to it."""
        if self.spec.inner is None:
            pytest.skip(f"{self.spec.name}: no inner seam declared (DriverSpec.inner)")
        case = self.spec.case()
        decoy = Case(f"{case.name} with a decoy model", case.contract, make=self.spec.model_mutant,
                     change=case.change, refused=case.refused)
        try:
            check_twin_model(decoy)
        except NotApplicable as why:
            pytest.skip(f"n/a: {why}")
        except AssertionError:
            return
        pytest.fail("a twin whose `model` is a decoy (the outside answered by a private model) passed "
                    "test_the_twin_moves_its_model: the ruler cannot tell a used model from a declared one")

    def test_d1_messages_round_trip(self):
        codec = self._codec()
        mismatches = round_trip_mismatches(codec)
        assert not mismatches, "\n".join(mismatches)

    def test_d1_covers_the_standard_messages(self):
        missing = missing_messages(self._codec(), self.spec.contract)
        assert not missing, f"{self.spec.name}: no D1 sample of {', '.join(missing)} ({self.spec.contract.key}'s standard messages)"

    def test_d1_a_lossy_codec_fails(self):
        assert round_trip_mismatches(lossy(self._codec())), "a codec that loses every field passed: the round trip cannot say no"

    def test_d3_protocol(self):
        # WHY the last rung (Zach, 2026-12-11: "the driver run kind of ends once you wrap it with the driver protocol ...
        # The driver shouldn't really depend on the component stuff"): no like_keras here; robot_components' C0-C2 judge
        # the component and RobotDx.
        try:
            check_protocol(self.spec.twin(), self.spec.contract)
        except ImportError as missing:
            pytest.skip(str(missing))

    def _codec(self):
        if getattr(self.spec, "software_only", None):
            # WHY a skip that names it, never a pass: a driver with no vendor layer has nothing for D1 to round-trip.
            pytest.skip(f"D1 does not apply to {self.spec.name}: {self.spec.software_only}")
        if getattr(self.spec, "messages", None) is None:
            pytest.skip(f"{self.spec.name}: no D1 codec declared yet (DriverSpec.messages, a ladder.MessageCodec)")
        return self.spec.messages


__all__ = ["ACTING_CHECKS", "DriverRulers"]
