"""Tests for scripts/check_file_limits.py."""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_file_limits.py"

pytestmark = pytest.mark.skipif(
    not SCRIPT.is_file(),
    reason="scripts/check_file_limits.py is only present in a source checkout",
)


def _write_pyproject(root: Path, *, max_lines: int = 10, test_max_lines: int = 20) -> None:
    (root / "pyproject.toml").write_text(
        "[tool.file_limits]\n"
        f"max_lines = {max_lines}\n"
        f"test_max_lines = {test_max_lines}\n"
        'exclude = [".venv", "generated/auto.py"]\n',
        encoding="utf-8",
    )


def _write_lines(path: Path, count: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(f"x = {i}\n" for i in range(count)), encoding="utf-8")


def test_walk_fallback_enforces_prod_test_limits_and_excludes(tmp_path: Path) -> None:
    _write_pyproject(tmp_path, max_lines=10, test_max_lines=20)
    _write_lines(tmp_path / "pkg" / "ok.py", 10)
    _write_lines(tmp_path / "pkg" / "too_big.py", 11)
    _write_lines(tmp_path / "tests" / "test_ok.py", 20)
    _write_lines(tmp_path / "tests" / "test_big.py", 21)
    _write_lines(tmp_path / "generated" / "auto.py", 50)
    _write_lines(tmp_path / ".venv" / "lib.py", 50)

    proc = subprocess.run(  # noqa: S603
        [sys.executable, str(SCRIPT), "--root", str(tmp_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 1
    assert "pkg/too_big.py: 11 lines exceeds prod limit of 10" in proc.stderr
    assert "tests/test_big.py: 21 lines exceeds test limit of 20" in proc.stderr
    assert "ok.py" not in proc.stderr
    assert "auto.py" not in proc.stderr
    assert ".venv" not in proc.stderr


def test_explicit_paths_pass_fail_and_skip_symlinks(tmp_path: Path) -> None:
    _write_pyproject(tmp_path, max_lines=5, test_max_lines=10)
    _write_lines(tmp_path / "ok.py", 5)
    _write_lines(tmp_path / "bad.py", 6)
    link = tmp_path / "link.py"
    link.symlink_to(tmp_path / "bad.py")

    ok_proc = subprocess.run(  # noqa: S603
        [sys.executable, str(SCRIPT), "--root", str(tmp_path), "ok.py", "link.py"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert ok_proc.returncode == 0

    bad_proc = subprocess.run(  # noqa: S603
        [sys.executable, str(SCRIPT), "--root", str(tmp_path), "bad.py"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad_proc.returncode == 1
    assert "bad.py: 6 lines exceeds prod limit of 5" in bad_proc.stderr


def test_git_discovery_respects_gitignore_and_untracked(tmp_path: Path) -> None:
    git_bin = shutil.which("git")
    if git_bin is None:
        pytest.skip("git is required for git discovery test")

    subprocess.run([git_bin, "init", "-q"], cwd=tmp_path, check=True)  # noqa: S603
    _write_pyproject(tmp_path, max_lines=5, test_max_lines=10)
    (tmp_path / ".gitignore").write_text("ignored/\n", encoding="utf-8")
    _write_lines(tmp_path / "tracked_ok.py", 5)
    _write_lines(tmp_path / "tracked_deleted.py", 50)
    _write_lines(tmp_path / "untracked_big.py", 6)
    _write_lines(tmp_path / "ignored" / "huge.py", 50)
    subprocess.run(  # noqa: S603
        [git_bin, "add", "pyproject.toml", ".gitignore", "tracked_ok.py", "tracked_deleted.py"],
        cwd=tmp_path,
        check=True,
    )
    (tmp_path / "tracked_deleted.py").unlink()

    proc = subprocess.run(  # noqa: S603
        [sys.executable, str(SCRIPT), "--root", str(tmp_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 1
    assert "untracked_big.py: 6 lines exceeds prod limit of 5" in proc.stderr
    assert "tracked_ok.py" not in proc.stderr
    assert "tracked_deleted.py" not in proc.stderr
    assert "ignored/huge.py" not in proc.stderr
