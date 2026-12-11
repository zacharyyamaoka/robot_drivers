"""The registry says only what a run showed: a skipped hardware rung is never a pass, a failure is never hidden, and a
declaration that its repo does not back up is named."""

from __future__ import annotations

from pathlib import Path

from robot_drivers.registry import Declaration, cells_of, lint, load, main, rung_of

REPO = Path(__file__).resolve().parents[1]
DRIVER = Declaration(REPO, "a driver", ("servo",), "tests/test_stock_driver_ladder.py::TestIdealServo")


def test_ruler_names_map_to_their_rungs():
    assert rung_of("test_twin_conformance[command]", DRIVER) == "D2"
    assert rung_of("test_the_twin_runs_on_the_standard_model", DRIVER) == "D2-inner"
    assert rung_of("test_inner_model_conformance[read]", DRIVER) == "D2-inner"
    assert rung_of("test_d1_messages_round_trip", DRIVER) == "D1"
    assert rung_of("test_d3_like_keras_component", DRIVER) == "D3"
    assert rung_of("test_something_else", DRIVER) is None


def test_a_cell_is_pass_fail_skip_or_not_declared():
    cells = cells_of([("test_twin_conformance[read]", "passed", ""),
                      ("test_twin_conformance[identify]", "skipped", "n/a: no identify"),
                      ("test_d1_messages_round_trip", "skipped", "no D1 codec declared yet"),
                      ("test_d3_like_keras_component", "failed", "no current_state"),
                      ("test_d0_vendor_only", "skipped", "D0 needs the device")], DRIVER)
    assert cells["D2"].status == "pass" and cells["D2"].reasons == []  # an n/a check is not a reason to skip the rung
    assert (cells["D1"].status, cells["D1"].reasons) == ("skip", ["no D1 codec declared yet"])
    assert cells["D3"].status == "fail"
    assert cells["D4"].status == "not declared"


def test_hardware_off_reads_as_skip_never_pass():
    cells = cells_of([("test_d0_vendor_only", "skipped", "D0 needs the device"),
                      ("test_d4_robotdx", "skipped", "runs in io-diagnostics' host")], DRIVER, hardware_off="until 2026-12-11")
    assert (cells["D0"].status, cells["D0"].reasons) == ("skip", ["hardware off (until 2026-12-11)"])
    assert (cells["D4"].status, cells["D4"].reasons) == ("skip", ["hardware off (until 2026-12-11)"])


def test_a_failure_beside_a_pass_fails_the_rung():
    cells = cells_of([("test_twin_conformance[read]", "passed", ""),
                      ("test_twin_conformance[command]", "failed", "did not move")], DRIVER)
    assert cells["D2"].status == "fail"


def test_lint_names_what_the_repo_does_not_back_up():
    assert lint(DRIVER) == []
    problems = lint(Declaration(REPO, "x", ("teleporter",), "tests/missing.py", backend="cloud",
                                rungs={"test_x": "D9"}))
    assert len(problems) == 4


def test_this_repo_declares_its_stock_drivers():
    # WHY load(REPO), not discover(REPO.parent): discover skips a worktree (its .git is a file), and this may run in one
    names = {d.name for d in load(REPO)}
    assert names == {"generic servo", "generic camera", "ideal servo", "ideal camera"}


def test_status_without_a_ledger_says_how_to_make_one(tmp_path, capsys):
    assert main(["status", "--ledger", str(tmp_path / "none.json")]) == 1
    assert "robot-drivers status --run" in capsys.readouterr().err
