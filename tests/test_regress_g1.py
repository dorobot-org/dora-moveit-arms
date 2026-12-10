"""G1's generated dataflows, judged from the app's measured results as for every other package."""
import pytest
import json
import importlib.util
import subprocess

from helpers import REPO, clean_env, dora_exe, render_exe, scaled
from regress import run_flow


@pytest.mark.dora
@pytest.mark.parametrize("flow", ["g1_fake", "g1_sim"])
def test_g1_named_poses(flow, tmp_path):
    run = run_flow(REPO / "g1", flow, tmp_path / "ws", stop_after_s=30)
    assert run.exit_code == 0, run.log
    assert not run.failed("named_poses"), run.log
    assert run.ok_steps("named_poses") == 6, run.log  # five different poses, then return home
    assert "[named_poses] done: 6/6 within 0.02 rad" in run.app_log, run.log
    assert "Traceback" not in run.log, run.log


@pytest.mark.dora
def test_g1_acceptance_has_five_goals_two_refusals_and_raw_evidence(tmp_path):
    evidence = tmp_path / "evidence"
    run = run_flow(REPO / "g1", "g1_acceptance", tmp_path / "ws", stop_after_s=30,
                   set={"APP_EVIDENCE_DIR": str(evidence)})
    assert run.exit_code == 0, run.log
    assert "[g1_acceptance] PASS: 5/5 goals, 2/2 rejections" in run.app_log, run.log
    assert "Traceback" not in run.log, run.log
    reports = list(evidence.glob("*/summary.json"))
    assert len(reports) == 1
    root = reports[0].parent
    summary = json.loads(reports[0].read_text())
    manifest = json.loads((root / "manifest.json").read_text())
    assert summary["complete"] is True and summary["passed"] is True
    assert summary["validation_scope"] == manifest["validation_scope"] == "sim"
    assert (summary["successes"], summary["rejections"]) == (5, 2)
    assert sum(c["kind"] == "pose" for c in summary["cases"]) == 2
    assert (root / "inputs" / "goals.json").is_file()
    assert (root / "joint_states.jsonl").stat().st_size > 0
    raw = [json.loads(line) for line in (root / "events.jsonl").read_text().splitlines()]
    spec = importlib.util.spec_from_file_location("g1_acceptance_check", REPO / "g1" / "apps" / "acceptance.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    cases = [{**case, "events": [event for event in raw if event["goal_id"] == case["goal_id"]]}
             for case in summary["cases"]]
    assert module.run_passed(cases, manifest["validation_scope"]), summary


@pytest.mark.dora
def test_g1_acceptance_cannot_label_fake_adapter_as_simulation(tmp_path):
    evidence, workspace = tmp_path / "evidence", tmp_path / "ws"
    rendered = subprocess.run(
        [render_exe(), "--package", str(REPO / "g1"), "--workspace", str(workspace),
         "--adapter", "g1_fake", "--app", "acceptance", "--planner", "ompl", "--name", "fake_acceptance",
         "--set", f"APP_EVIDENCE_DIR={evidence}"],
        env=clean_env(), capture_output=True, text=True,
    )
    assert rendered.returncode == 0, rendered.stdout + rendered.stderr
    result = subprocess.run([dora_exe(), "run", "fake_acceptance.gen.yml", "--stop-after", f"{scaled(5)}s"],
                            cwd=workspace / "flows/fake_acceptance", env=clean_env(), capture_output=True, text=True)
    assert result.returncode != 0, result.stdout + result.stderr
    assert not any(json.loads(path.read_text()).get("validation_scope") == "sim"
                   for path in evidence.glob("*/manifest.json"))
