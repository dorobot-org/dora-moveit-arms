"""Checks every package goes through: flows render, L0 passes, NOTICE.md and README.md exist."""
import subprocess
from pathlib import Path
import sys

import pytest

from helpers import CORE, arm_ids, clean_env, package_arms, packages
from dora_moveit.description.package import load_package
from dora_moveit.render.render import render_flow, request_from_preset


def _flows():
    return [(p, flow) for p in packages() for flow in sorted(load_package(p).flows)]


@pytest.mark.parametrize("pkg,flow", _flows(), ids=lambda v: v if isinstance(v, str) else v.name)
def test_every_flow_renders(pkg, flow, tmp_path):
    packages_ = [load_package(pkg)]
    rendered = render_flow(packages_, request_from_preset(packages_, flow), tmp_path / "ws", python=sys.executable)
    nodes = {n["id"]: n for n in rendered.dataflow["nodes"]}
    description = nodes["app"]["env"]["ROBOT_DESCRIPTION"]
    root = pkg.resolve()
    assert root in Path(description).resolve().parents, description
    assert Path(description).is_file()


@pytest.mark.parametrize("pkg,arm", package_arms(), ids=arm_ids())
def test_level0_passes(pkg, arm, tmp_path):
    run = CORE / "tools" / "conformance" / "run.py"
    proc = subprocess.run(
        [sys.executable, str(run), "check", "--package", str(pkg), "--arm", arm, "--level", "0",
         "--workspace", str(tmp_path)],
        env=clean_env(), capture_output=True, text=True, timeout=300)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "level: L0" in proc.stdout, proc.stdout


@pytest.mark.parametrize("pkg", packages(), ids=lambda p: p.name)
def test_notice_and_readme_exist(pkg):
    for name in ("NOTICE.md", "README.md"):
        f = pkg / name
        assert f.is_file(), f"{pkg.name}: {name} is missing"
        assert f.read_text().strip(), f"{pkg.name}: {name} is empty"
