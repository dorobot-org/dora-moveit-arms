import os
import subprocess

import pytest

from helpers import REPO

SCRIPT = REPO / "tools" / "prepush_check.sh"
NOREPLY = "dev@users.noreply.github.com"
WORD = "forbiddenword"


def git(repo, *args, **env):
    e = dict(os.environ, **env)
    return subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True, text=True, env=e)


def commit(repo, files, msg="c", email=NOREPLY):
    for name, content in files.items():
        p = repo / name
        if content is None:
            p.unlink()
        else:
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(content)
    git(repo, "add", "-A")
    git(
        repo, "commit", "-q", "-m", msg,
        GIT_AUTHOR_NAME="d", GIT_AUTHOR_EMAIL=email,
        GIT_COMMITTER_NAME="d", GIT_COMMITTER_EMAIL=email,
    )


@pytest.fixture
def repo(tmp_path):
    git(tmp_path, "init", "-q", "-b", "main")
    (tmp_path / ".local").mkdir()
    (tmp_path / ".local" / "denylist.txt").write_text(WORD + "\n")
    (tmp_path / ".gitignore").write_text(".local/\n")
    commit(tmp_path, {".gitignore": ".local/\n"}, "init")
    return tmp_path


def run(repo, *args):
    return subprocess.run(
        ["bash", str(SCRIPT), "main", *args], cwd=repo, capture_output=True, text=True
    )


def test_passes_on_clean_history(repo):
    commit(repo, {"a/x.txt": "hello\n"})
    r = run(repo, "--exclude", "b")
    assert r.returncode == 0, r.stdout + r.stderr


def test_excluded_package_anywhere_in_history_fails(repo):
    commit(repo, {"b/y.txt": "y\n"})
    commit(repo, {"b/y.txt": None})
    r = run(repo, "--exclude", "b")
    assert r.returncode == 1
    assert "b/" in r.stdout + r.stderr


def test_denylisted_word_in_old_commit_fails(repo):
    commit(repo, {"a/x.txt": f"see {WORD}\n"})
    commit(repo, {"a/x.txt": "clean\n"})
    r = run(repo)
    assert r.returncode == 1
    assert WORD in r.stdout + r.stderr


def test_non_noreply_author_fails(repo):
    commit(repo, {"a/x.txt": "x\n"}, email="someone@example.com")
    r = run(repo)
    assert r.returncode == 1
    assert "someone@example.com" in r.stdout + r.stderr


def test_denylist_without_trailing_newline_checks_last_word(repo):
    (repo / ".local" / "denylist.txt").write_bytes(b"other\r\n\r\nlastword")
    commit(repo, {"a/x.txt": "has lastword inside\n"})
    r = run(repo)
    assert r.returncode == 1
    assert "lastword" in r.stdout + r.stderr


def test_denylisted_word_only_in_commit_message_fails(repo):
    commit(repo, {"a/x.txt": "ok\n"}, msg=f"mention {WORD}")
    r = run(repo)
    assert r.returncode == 1


def test_denylist_match_is_case_insensitive(repo):
    commit(repo, {"a/x.txt": f"{WORD.upper()}\n"})
    r = run(repo)
    assert r.returncode == 1


def test_blank_denylist_lines_do_not_match_everything(repo):
    (repo / ".local" / "denylist.txt").write_text(f"\n\n{WORD}\n\n")
    commit(repo, {"a/x.txt": "fine\n"})
    assert run(repo).returncode == 0


def test_output_has_commit_and_word_not_line(repo):
    commit(repo, {"a/x.txt": f"secret context {WORD} more\n"})
    r = run(repo)
    assert WORD in r.stdout and "secret context" not in r.stdout


def test_missing_denylist_is_a_usage_error(repo):
    (repo / ".local" / "denylist.txt").unlink()
    r = run(repo)
    assert r.returncode == 2


# Patterns are built by concatenation so that this file does not match them itself.
LOCAL_PATH = "/" + "home/someone/work"
LOCAL_MNT = "/" + "mnt/disk/x"
PRIVATE_IP = "192" + ".168.1.20"


def test_local_path_added_then_removed_fails(repo):
    commit(repo, {"a/x.txt": f"path {LOCAL_PATH}\n"})
    commit(repo, {"a/x.txt": "clean\n"})
    r = run(repo)
    assert r.returncode == 1
    assert "local path" in r.stdout and "someone" not in r.stdout


def test_mnt_path_in_history_fails(repo):
    commit(repo, {"a/x.txt": f"{LOCAL_MNT}\n"})
    commit(repo, {"a/x.txt": None})
    assert run(repo).returncode == 1


@pytest.mark.parametrize("ip", ["192" + ".168.0.5", "10" + ".1.2.3", "172" + ".16.0.1", "172" + ".31.255.9"])
def test_private_ip_added_then_removed_fails(repo, ip):
    commit(repo, {"a/x.txt": f"host {ip}\n"})
    commit(repo, {"a/x.txt": "clean\n"})
    r = run(repo)
    assert r.returncode == 1
    assert "private IPv4" in r.stdout and ip not in r.stdout


def test_public_and_version_numbers_are_not_flagged(repo):
    commit(repo, {"a/x.txt": "8.8.8.8 and 1.10.0.1 and 172" + ".32.0.1 and 110.1.2.3 and 172" + ".15.0.1\n"})
    r = run(repo)
    assert r.returncode == 0, r.stdout


def test_binary_file_is_not_scanned(repo):
    (repo / "a").mkdir()
    (repo / "a" / "m.bin").write_bytes(b"\0\0" + LOCAL_PATH.encode() + b"\0" + PRIVATE_IP.encode())
    git(repo, "add", "-A")
    commit(repo, {})
    assert run(repo).returncode == 0
