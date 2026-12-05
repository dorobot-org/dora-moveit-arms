import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

import pytest  # noqa: E402

from helpers import clean_env, dora_exe  # noqa: E402

_version_checked = False


def pytest_configure(config):
    config.addinivalue_line("markers", "dora: needs dora-cli 1.1.0 and runs dataflows")


def pytest_collection_modifyitems(config, items):
    global _version_checked
    if _version_checked or not any(i.get_closest_marker("dora") for i in items):
        return
    _version_checked = True
    try:
        out = subprocess.run(
            [dora_exe(), "--version"], capture_output=True, text=True, env=clean_env(), timeout=30
        )
        text = out.stdout + out.stderr
    except (OSError, RuntimeError) as e:
        text = f"cannot run: {e}"
    if not re.search(r"\bdora-cli 1\.1\.0\b", text):
        pytest.exit(
            f"the dora found is not 1.1.0 (got {text.strip()!r}); "
            "run inside the environment the requirements are installed in",
            returncode=3,
        )
