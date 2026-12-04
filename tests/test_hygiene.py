import re
import subprocess

from helpers import REPO, VENV_BIN, clean_env, packages

# Built by concatenation so this file does not match its own patterns.
PATH_RE = re.compile("/" + "home/|/" + "mnt/|/" + "Users/")
IP_RE = re.compile(r"\b(10\.\d+|172\.(1[6-9]|2\d|3[01])|192" + r"\.168)\.\d+\.\d+\b")


def _tracked():
    out = subprocess.run(
        ["git", "ls-files", "-z"], cwd=REPO, capture_output=True, check=True
    ).stdout.decode()
    return [REPO / n for n in out.split("\0") if n]


def test_tracked_files_have_no_private_paths_or_ips():
    hits = []
    for f in _tracked():
        if not f.is_file():
            continue
        try:
            text = f.read_bytes().decode("utf-8")
        except UnicodeDecodeError:
            continue
        for n, line in enumerate(text.splitlines(), 1):
            if PATH_RE.search(line) or IP_RE.search(line):
                hits.append(f"{f.relative_to(REPO)}:{n}")
    assert not hits, "private paths or IPs in tracked files: " + ", ".join(hits)


def test_apps_do_not_reach_into_the_core_tree():
    forbidden = ["move_group_demo", "lebai_demo", "ROBOT_CONFIG_MODULE", "examples/"]
    hits = []
    for pkg in packages():
        for f in sorted((pkg / "apps").glob("*.py")):
            text = f.read_text(encoding="utf-8")
            hits += [f"{f.relative_to(REPO)}: {w}" for w in forbidden if w in text]
    assert not hits, "; ".join(hits)


def test_clean_env_strips_ros_and_sets_headless(monkeypatch):
    monkeypatch.setenv("PYTHONPATH", "/opt/ros")
    monkeypatch.setenv("AMENT_PREFIX_PATH", "/opt/ros")
    env = clean_env()
    assert "PYTHONPATH" not in env and "AMENT_PREFIX_PATH" not in env
    assert env["MUJOCO_HEADLESS"] == "1"
    assert env["PATH"].startswith(str(VENV_BIN))
