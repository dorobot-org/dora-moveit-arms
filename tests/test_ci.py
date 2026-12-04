"""The CI workflow matches the repository: one L2 job per package directory, and a core pin the README states."""
import re

import yaml

from helpers import REPO, packages

WORKFLOW = REPO / ".github" / "workflows" / "check.yml"
SHA_RE = re.compile(r"^[0-9a-f]{40}$")


def _workflow() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))


def _core_checkout_ref(job: dict) -> str:
    for step in job["steps"]:
        with_ = step.get("with") or {}
        if with_.get("repository") == "dora-rs/dora-moveit":
            return str(with_["ref"])
    raise AssertionError("no step checks out dora-rs/dora-moveit")


def test_matrix_matches_package_dirs():
    matrix = _workflow()["jobs"]["l2"]["strategy"]["matrix"]["package"]
    assert sorted(matrix) == sorted(p.name for p in packages())


def test_core_is_pinned_to_a_full_sha():
    jobs = _workflow()["jobs"]
    refs = {name: _core_checkout_ref(job) for name, job in jobs.items()}
    assert set(refs) == {"test", "l2"}
    for name, ref in refs.items():
        assert SHA_RE.match(ref), f"job {name}: core ref {ref!r} is not a 40-digit hex commit"
    assert len(set(refs.values())) == 1, refs
    readme = (REPO / "README.md").read_text(encoding="utf-8")
    section = re.search(r"^## Core version\n(.*?)(?=^## |\Z)", readme, re.MULTILINE | re.DOTALL)
    assert section, "README.md has no 'Core version' section"
    assert set(re.findall(r"\b[0-9a-f]{40}\b", section.group(1))) == set(refs.values())


def test_core_root_and_time_scale_are_set():
    wf = _workflow()
    for name, job in wf["jobs"].items():
        env = {**(wf.get("env") or {}), **(job.get("env") or {})}
        assert env.get("ARMS_TIME_SCALE") == "3", name
        assert "dora-moveit" in str(env.get("DORA_MOVEIT_ROOT", "")), name


def test_l2_runs_after_the_plain_tests_with_read_only_permissions():
    wf = _workflow()
    assert wf["jobs"]["l2"]["needs"] == "test"
    assert wf["permissions"] == {"contents": "read"}


def test_verified_entries_name_the_pinned_core():
    pin = _core_checkout_ref(_workflow()["jobs"]["test"])
    for pkg in packages():
        manifest = yaml.safe_load((pkg / "dora_moveit_package.yaml").read_text(encoding="utf-8"))
        commit = str(manifest["verified"][-1]["core"]["commit"])
        assert len(commit) >= 7 and pin.startswith(commit), f"{pkg.name}: verified core commit {commit} is not the pin"
