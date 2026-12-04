"""Run a generated dataflow of a package for a fixed time and read what its app printed.

``dora run --stop-after`` ends with exit 0 when the time is up, even when the app failed half way, so a regression
test must also check the app's own lines (``ok_steps``, ``failed``) and its completion marker, not only ``exit_code``.
"""
import json
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

from helpers import CORE, clean_env, dora_exe, scaled


@dataclass
class FlowRun:
    exit_code: int
    log: str       # dora run's stdout + stderr, then every node log of this run under <flow dir>/out/<run>/
    app_log: str   # the app node's output only (out/<run>/log_app.jsonl), one message per line

    def ok_steps(self, app: str) -> int:
        """Number of ``[<app>] step <n> ...: ok`` lines (a line may continue after ``ok``, e.g. ``ok, error 0.001 rad``)."""
        pattern = re.compile(rf"^\[{re.escape(app)}\] step \d+ .*: ok\b", re.MULTILINE)
        return len(pattern.findall(self.app_log))

    def failed(self, app: str) -> list[str]:
        """Lines ``[<app>] ...`` that contain FAILED."""
        prefix = f"[{app}] "
        return [ln for ln in self.app_log.splitlines() if ln.startswith(prefix) and "FAILED" in ln]


def read_node_log(path: Path) -> str:
    """The messages of a dora 1.1 node log (``out/<run>/log_<node>.jsonl``, one JSON object per line), one per line."""
    lines = []
    for raw in path.read_text(errors="replace").splitlines():
        try:
            lines.append(str(json.loads(raw)["msg"]))
        except (ValueError, KeyError, TypeError):
            lines.append(raw)
    return "\n".join(lines) + "\n"


def render(package: Path, flow: str, workspace: Path, set: dict[str, str] | None = None, env: dict[str, str] | None = None):
    cmd = [sys.executable, str(CORE / "tools" / "render" / "render.py"), "--package", str(package),
           "--workspace", str(workspace), "--flow", flow]
    for key, value in (set or {}).items():
        cmd += ["--set", f"{key}={value}"]
    proc = subprocess.run(cmd, env=clean_env(**(env or {})), capture_output=True, text=True)
    assert proc.returncode == 0, f"render failed:\n{proc.stdout}{proc.stderr}"


def run_flow(package: Path, flow: str, workspace: Path, stop_after_s: int,
             set: dict[str, str] | None = None, env: dict[str, str] | None = None) -> FlowRun:
    """Render ``flow`` of ``package`` into the (fresh) ``workspace``, run it ``stop_after_s`` seconds and collect the logs.

    No ``timeout`` wrapper: ``--stop-after`` is the limit, and the caller picks it from a measured run time;
    it is multiplied by ``ARMS_TIME_SCALE`` (see ``helpers.time_scale``).
    """
    render(package, flow, workspace, set, env)
    flow_dir = workspace / "flows" / flow
    proc = subprocess.run([dora_exe(), "run", f"{flow}.gen.yml", "--stop-after", f"{scaled(stop_after_s)}s"],
                          cwd=flow_dir, env=clean_env(**(env or {})), capture_output=True, text=True)
    out = flow_dir / "out"   # dora 1.1 writes out/<dataflow uuid>/log_<node>.jsonl
    runs = [d for d in out.iterdir() if d.is_dir()] if out.is_dir() else []
    assert len(runs) <= 1, (f"{out} holds {len(runs)} run directories: run_flow needs a fresh workspace "
                            "(a new tmp_path), or the logs of an earlier run would be mixed in")
    run_dir = runs[0] if runs else None
    log = proc.stdout + proc.stderr
    app_log = ""
    for path in sorted(run_dir.glob("log_*.jsonl")) if run_dir else []:
        text = read_node_log(path)
        log += f"\n--- {path.name} ---\n{text}"
        if path.name == "log_app.jsonl":
            app_log = text
    return FlowRun(proc.returncode, log, app_log)
