"""Shared helpers for the arm package tests."""
import math
import os
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
# The environment that runs pytest: its commands (dora-moveit-render, dora-moveit-check, dora) come first.
ENV_BIN = Path(sys.executable).parent


def packages() -> list[Path]:
    """Top-level directories of the repo that contain dora_moveit_package.yaml, sorted by name."""
    return sorted(
        p for p in REPO.iterdir() if p.is_dir() and (p / "dora_moveit_package.yaml").is_file()
    )


def clean_env(**extra) -> dict[str, str]:
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    env.pop("AMENT_PREFIX_PATH", None)
    env["PATH"] = f"{ENV_BIN}{os.pathsep}{env.get('PATH', '')}"
    env["MUJOCO_HEADLESS"] = "1"
    env.update(extra)
    return env


def tool(name: str) -> str:
    """Path of the command ``name``: in the environment that runs pytest first, then on PATH; a clear error if missing."""
    candidate = ENV_BIN / name
    if candidate.is_file() and os.access(candidate, os.X_OK):
        return str(candidate)
    found = shutil.which(name)
    if found:
        return found
    raise RuntimeError(
        f"{name} not found in {ENV_BIN} or on PATH: install the requirements into the environment that runs "
        "pytest (uv pip install -r requirements.txt)")


def dora_exe() -> str:
    return tool("dora")


def render_exe() -> str:
    return tool("dora-moveit-render")


def check_exe() -> str:
    return tool("dora-moveit-check")


def package_arms() -> list[tuple[Path, str]]:
    """(package directory, arm name) for every arm every package provides."""
    from dora_moveit.description.package import load_package

    return [(p, arm) for p in packages() for arm in sorted(load_package(p).provides_arms)]


def arm_ids() -> list[str]:
    return [f"{p.name}-{arm}" for p, arm in package_arms()]


def time_scale() -> float:
    """The multiplier for every time limit of the tests: env ``ARMS_TIME_SCALE``, a float of at least 1 (default 1).

    The limits are twice the duration measured on a fast desktop; a slower machine (a CI runner) sets a larger scale.
    """
    raw = os.environ.get("ARMS_TIME_SCALE", "1.0")
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f"ARMS_TIME_SCALE must be a number of at least 1, got {raw!r}") from None
    if not math.isfinite(value) or value < 1.0:
        raise ValueError(f"ARMS_TIME_SCALE must be a finite number of at least 1, got {raw!r}")
    return value


def scaled(seconds: float) -> int:
    """``seconds`` times :func:`time_scale`, rounded up to whole seconds."""
    return math.ceil(seconds * time_scale())
