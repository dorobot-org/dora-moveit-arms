"""The CI workflow matches the repository: one L2 job per package directory, and a core that is installed from git."""
import re

import yaml

from helpers import REPO, packages

WORKFLOW = REPO / ".github" / "workflows" / "check.yml"
REQUIREMENTS = REPO / "requirements.txt"
CORE_URL = "https://github.com/dora-rs/dora-moveit"
CORE_LINE_RE = re.compile(
    r"^(?P<name>dora-moveit|dora-mujoco) @ git\+" + re.escape(CORE_URL) + r"@(?P<sha>[0-9a-f]{40})"
    r"#subdirectory=(?P<sub>dora_moveit|dora-mujoco)\s*$",
    re.MULTILINE)


def _workflow() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))


def _core_pin() -> str:
    """The 40-digit commit both core lines of requirements.txt point at."""
    found = {m["name"]: m for m in CORE_LINE_RE.finditer(REQUIREMENTS.read_text(encoding="utf-8"))}
    assert set(found) == {"dora-moveit", "dora-mujoco"}, "requirements.txt needs one pinned line each for dora-moveit and dora-mujoco"
    assert {name: m["sub"] for name, m in found.items()} == {"dora-moveit": "dora_moveit", "dora-mujoco": "dora-mujoco"}
    shas = {m["sha"] for m in found.values()}
    assert len(shas) == 1, f"the two core lines name different commits: {shas}"
    return shas.pop()


def test_matrix_matches_package_dirs():
    matrix = _workflow()["jobs"]["l2"]["strategy"]["matrix"]["package"]
    assert sorted(matrix) == sorted(p.name for p in packages())


def test_workflow_does_not_check_out_the_core():
    wf = _workflow()
    assert set(wf["jobs"]) == {"test", "l2"}
    for name, job in wf["jobs"].items():
        for step in job["steps"]:
            repo = str((step.get("with") or {}).get("repository", ""))
            assert "dora-moveit" not in repo, f"job {name} checks out the core"
    assert "DORA_MOVEIT_ROOT" not in WORKFLOW.read_text(encoding="utf-8")


def test_workflow_installs_requirements():
    for name, job in _workflow()["jobs"].items():
        runs = "\n".join(str(s.get("run", "")) for s in job["steps"])
        assert "-r requirements.txt" in runs, name


def test_core_is_pinned_to_one_full_sha_the_readme_states():
    pin = _core_pin()
    readme = (REPO / "README.md").read_text(encoding="utf-8")
    section = re.search(r"^## Core version\n(.*?)(?=^## |\Z)", readme, re.MULTILINE | re.DOTALL)
    assert section, "README.md has no 'Core version' section"
    assert set(re.findall(r"\b[0-9a-f]{40}\b", section.group(1))) == {pin}


def test_time_scale_is_set():
    wf = _workflow()
    for name, job in wf["jobs"].items():
        env = {**(wf.get("env") or {}), **(job.get("env") or {})}
        assert env.get("ARMS_TIME_SCALE") == "3", name


def test_l2_runs_after_the_plain_tests_with_read_only_permissions():
    wf = _workflow()
    assert wf["jobs"]["l2"]["needs"] == "test"
    assert wf["permissions"] == {"contents": "read"}


def test_verified_entries_name_the_pinned_core():
    pin = _core_pin()
    for pkg in packages():
        manifest = yaml.safe_load((pkg / "dora_moveit_package.yaml").read_text(encoding="utf-8"))
        commit = str(manifest["verified"][-1]["core"]["commit"])
        assert commit == pin[:7], f"{pkg.name}: newest verified core commit {commit} is not {pin[:7]}"
