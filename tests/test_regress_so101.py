"""Dataflow regression for the so101 package: generated flows run end to end, judged on the app's own output."""
import pytest

from helpers import REPO
from regress import run_flow

PKG = REPO / "so101"

# Time limit (--stop-after): 2x the measured run time, rounded up to 10 s. The dataflow keeps running after the app
# has finished (timers), so the run lasts the full limit; "measured" is render start to the app's completion line.
NAMED_POSES_S = 20  # measured 9.1 s on so101_sim, 8.7 s on so101_fake (5 moves) -> 18.2 s -> 20 s


@pytest.mark.dora
@pytest.mark.parametrize("flow", ["so101_sim", "so101_fake"])
def test_named_poses_sim_and_fake(flow, tmp_path):
    run = run_flow(PKG, flow, tmp_path, NAMED_POSES_S)
    assert run.exit_code == 0, run.log
    assert run.failed("named_poses") == [], run.app_log
    assert run.ok_steps("named_poses") == 5, run.app_log
    # steps: home, safe, zero, up (the description's four named poses), then home again
    assert "[named_poses] done: 5/5" in run.app_log, run.log
    assert "Traceback" not in run.log
