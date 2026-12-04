"""Dataflow regression for the ur5e package: generated flows run end to end, judged on the app's own output."""
import pytest

from helpers import REPO
from regress import run_flow

PKG = REPO / "ur5e"

# Time limit (--stop-after): 2x the measured run time, rounded up to 10 s. The dataflow keeps running after the app
# has finished (timers), so the run lasts the full limit; "measured" is render start to the app's completion line.
NAMED_POSES_S = 40  # measured 15.4 s on ur5e_sim, 11.8 s on ur5e_fake (5 moves) -> 30.8 s -> 40 s


@pytest.mark.dora
@pytest.mark.parametrize("flow", ["ur5e_sim", "ur5e_fake"])
def test_named_poses_sim_and_fake(flow, tmp_path):
    run = run_flow(PKG, flow, tmp_path, NAMED_POSES_S)
    assert run.exit_code == 0, run.log
    assert run.failed("named_poses") == [], run.app_log
    assert run.ok_steps("named_poses") == 5, run.app_log
    # steps: home, safe, zero, up (the description's four named poses), then home again
    assert "[named_poses] done: 5/5" in run.app_log, run.log


MOVEIT_EXAMPLE_S = 50  # measured about 23 s on ur5e_sim (render + startup + 6 moves, app 21 s) -> 46 s -> 50 s


@pytest.mark.dora
def test_moveit_example(tmp_path):
    run = run_flow(PKG, "ur5e_moveit_example", tmp_path, MOVEIT_EXAMPLE_S)
    assert run.exit_code == 0, run.log
    assert run.failed("moveit_example") == [], run.app_log
    # baseline: 6 trajectories; the app makes six motion calls (home, joint goal, pose goal, Cartesian path,
    # home with the obstacle, home again)
    assert run.ok_steps("moveit_example") == 6, run.app_log
    # the example executes a partial path (fraction above 0.5, as upstream); the regression requires the whole path
    assert "[moveit_example] cartesian: succeeded, fraction 1.00" in run.app_log, run.log
    assert "Example complete!" in run.app_log, run.log
    assert "Traceback" not in run.log
