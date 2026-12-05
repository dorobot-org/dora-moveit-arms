"""Dataflow regression for the gen72 package: generated flows run end to end, judged on the app's own output."""
import re

import pytest

from helpers import REPO
from regress import run_flow

PKG = REPO / "gen72"

# Time limit (--stop-after): 2x the measured run time, rounded up to 10 s. The dataflow keeps running after the app
# has finished (timers), so the run lasts the full limit; "measured" is render start to the app's completion line.
NAMED_POSES_S = 20  # measured 6.3 s on gen72_sim, 6.1 s on gen72_fake (4 moves) -> 12.6 s -> 20 s


@pytest.mark.dora
@pytest.mark.parametrize("flow", ["gen72_sim", "gen72_fake"])
def test_named_poses_sim_and_fake(flow, tmp_path):
    run = run_flow(PKG, flow, tmp_path, NAMED_POSES_S)
    assert run.exit_code == 0, run.log
    assert run.failed("named_poses") == [], run.app_log
    assert run.ok_steps("named_poses") == 4, run.app_log
    # steps: home, safe, zero (the description's three named poses), then home again; the count includes the
    # final return home, so the completion line says 4/4
    assert "[named_poses] done: 4/4" in run.app_log, run.log
    assert "Traceback" not in run.log


MOVEIT_EXAMPLE_S = 40  # measured 15.9 s on gen72_sim (render + startup + 6 moves) -> 31.8 s -> 40 s
GRASPING_S = 30  # measured 12.9 s on gen72_sim (render + startup + 7 moves) -> 25.8 s -> 30 s
CUSTOM_DEMO_S = 10  # measured 1.6 s on gen72_sim (the app connects, prints one line and exits) -> 3.2 s -> 10 s


@pytest.mark.dora
def test_moveit_example(tmp_path):
    run = run_flow(PKG, "gen72_moveit_example", tmp_path, MOVEIT_EXAMPLE_S)
    assert run.exit_code == 0, run.log
    assert run.failed("moveit_example") == [], run.app_log
    # new baseline: 6; the app makes six motion calls (home, joint goal, pose goal, Cartesian path, home with the
    # box in the planning scene, home again)
    assert run.ok_steps("moveit_example") == 6, run.app_log
    # the example executes a partial path (fraction above 0.5, as upstream); the regression requires the whole path
    assert "[moveit_example] cartesian: succeeded, fraction 1.00" in run.app_log, run.log
    assert "Example complete!" in run.app_log, run.log
    assert "Traceback" not in run.log


@pytest.mark.dora
def test_grasping(tmp_path):
    run = run_flow(PKG, "gen72_grasping", tmp_path, GRASPING_S)
    assert run.exit_code == 0, run.log
    assert run.failed("grasping") == [], run.app_log
    # seven motion calls: the initial home, then six of the seven numbered stages (stage 3, the gripper, does not move)
    assert run.ok_steps("grasping") == 7, run.app_log
    assert "Grasping sequence complete." in run.app_log, run.log
    assert "Traceback" not in run.log


@pytest.mark.dora
def test_custom_demo(tmp_path):
    run = run_flow(PKG, "gen72_custom_demo", tmp_path, CUSTOM_DEMO_S)
    assert run.exit_code == 0, run.log
    assert "connected to gen72" in run.app_log, run.log  # a demo that never connected is killed by --stop-after with exit 0
    assert "Traceback" not in run.log


AVOIDANCE_S = 20  # measured 9.2 s on gen72_sim (render + startup + 3 moves) -> 18.4 s -> 20 s
AVOIDANCE_PROBE_S = 30  # measured 10.7 s on gen72_sim with APP_PROBE=1 (render + startup + home + probe + 2 moves) -> 21.4 s -> 30 s


@pytest.mark.dora
def test_avoidance(tmp_path):
    run = run_flow(PKG, "gen72_avoidance", tmp_path, AVOIDANCE_S)
    assert run.exit_code == 0, run.log
    assert run.failed("avoidance") == [], run.app_log
    # three motion calls: home, the joint goal (box in the planning scene), home again
    assert run.ok_steps("avoidance") == 3, run.app_log
    # the detour is proved: the path the arm followed keeps a positive distance from the box
    match = re.search(r"min clearance to obstacle_box: (-?[0-9.]+) m", run.app_log)
    assert match, run.app_log
    assert float(match.group(1)) > 0.0, run.app_log
    assert "Avoidance demo complete." in run.app_log, run.log
    assert "Traceback" not in run.log


@pytest.mark.dora
def test_avoidance_probe(tmp_path):
    run = run_flow(PKG, "gen72_avoidance", tmp_path, AVOIDANCE_PROBE_S, set={"APP_PROBE": "1"})
    assert "[APP_PROBE] PASS" in run.app_log, run.log
    assert "[APP_PROBE] FAIL" not in run.app_log, run.log
    assert run.failed("avoidance") == [], run.app_log
    assert run.ok_steps("avoidance") == 3, run.app_log
    assert "Avoidance demo complete." in run.app_log, run.log
    assert "Traceback" not in run.log
    assert run.exit_code == 0, run.log
