"""Dataflow regression for the lebai_lm3 package: generated flows run end to end, judged on the app's own output."""
import subprocess

import pytest

from helpers import REPO, VENV_BIN
from regress import run_flow

PKG = REPO / "lebai_lm3"

# Time limits (--stop-after): 2x the measured run time, rounded up to 10 s. The dataflow keeps running after the app
# has finished (timers), so the run lasts the full limit; "measured" is render start to the app's completion line.
INSPECTION_S = 20   # measured 6.7 s (render + startup + 4 moves) -> 13.5 s -> 20 s
NAMED_POSES_S = 10  # measured 3.7 s on lm3_sim, 3.5 s on lm3_fake -> 7.4 s -> 10 s


@pytest.mark.dora
def test_inspection_default_vars_without_opencv(tmp_path):
    cv2 = subprocess.run([str(VENV_BIN / "python"), "-c", "import cv2"], capture_output=True)
    if cv2.returncode == 0:
        pytest.fail("OpenCV is installed in the venv: this check requires an environment without it "
                    "(the default vars must not open a camera)")
    run = run_flow(PKG, "lebai_lm3_inspection", tmp_path, INSPECTION_S)
    assert run.exit_code == 0, run.log
    assert run.failed("inspection") == [], run.app_log
    assert run.ok_steps("inspection") == 4, run.app_log   # baseline: 4 trajectories (3 viewpoints and home)
    assert "Inspection complete. Returned home." in run.app_log, run.log
    assert "not_arrived" not in run.log
    assert "Traceback" not in run.log


@pytest.mark.dora
@pytest.mark.parametrize("flow", ["lm3_sim", "lm3_fake"])
def test_named_poses_sim_and_fake(flow, tmp_path):
    run = run_flow(PKG, flow, tmp_path, NAMED_POSES_S)
    assert run.exit_code == 0, run.log
    assert run.failed("named_poses") == [], run.app_log
    assert run.ok_steps("named_poses") == 3, run.app_log
    assert "[named_poses] done: 3/3" in run.app_log, run.log   # steps: home, safe, then home again
