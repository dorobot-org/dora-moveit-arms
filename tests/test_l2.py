"""Level 2 of the conformance check (simulation adapter, core backbone, the core's L2 app) for every package."""
import subprocess
import sys
from pathlib import Path

import pytest

from helpers import CORE, arm_ids, clean_env, package_arms, scaled


def run_l2(pkg: Path, arm: str, tmp_path) -> subprocess.CompletedProcess:
    run = CORE / "tools" / "conformance" / "run.py"
    return subprocess.run(
        [sys.executable, str(run), "check", "--package", str(pkg), "--arm", arm, "--level", "2",
         "--workspace", str(tmp_path)],
        env=clean_env(), capture_output=True, text=True,
        timeout=scaled(110))  # times ARMS_TIME_SCALE; 2x the slowest L1 + L2 run, rounded up to 10 s


@pytest.mark.dora
@pytest.mark.parametrize("pkg,arm", package_arms(), ids=arm_ids())
def test_level2(pkg, arm, tmp_path):
    proc = run_l2(pkg, arm, tmp_path)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "level: L2" in proc.stdout, proc.stdout
