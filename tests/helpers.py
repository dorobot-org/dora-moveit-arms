"""Shared helpers for the arm package tests."""
import math
import os
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
VENV_BIN = REPO / ".venv" / "bin"

_core = os.environ.get("DORA_MOVEIT_ROOT")
if not _core:
    pytest.exit("DORA_MOVEIT_ROOT is not set: point it at a dora-moveit core checkout", returncode=2)
CORE = Path(_core)


def packages() -> list[Path]:
    """Top-level directories of the repo that contain dora_moveit_package.yaml, sorted by name."""
    return sorted(
        p for p in REPO.iterdir() if p.is_dir() and (p / "dora_moveit_package.yaml").is_file()
    )


def clean_env(**extra) -> dict[str, str]:
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    env.pop("AMENT_PREFIX_PATH", None)
    env["PATH"] = f"{VENV_BIN}{os.pathsep}{env.get('PATH', '')}"
    env["DORA_MOVEIT_ROOT"] = str(CORE)
    env["MUJOCO_HEADLESS"] = "1"
    env.update(extra)
    return env


def dora_exe() -> str:
    return str(VENV_BIN / "dora")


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
