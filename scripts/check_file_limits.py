"""Enforce physical line-count limits from ``[tool.file_limits]`` in ``pyproject.toml``."""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class FileLimitsConfig:
    max_lines: int
    test_max_lines: int
    exclude: tuple[str, ...]


@dataclass(frozen=True)
class Violation:
    path: Path
    lines: int
    limit: int
    kind: str


def _require_positive_int(value: object, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        msg = f"[tool.file_limits].{name} must be a positive integer"
        raise ValueError(msg)
    return value


def load_config(pyproject_path: Path) -> FileLimitsConfig:
    with pyproject_path.open("rb") as fh:
        data = tomllib.load(fh)
    section = data.get("tool", {}).get("file_limits")
    if section is None:
        msg = f"missing [tool.file_limits] in {pyproject_path}"
        raise ValueError(msg)
    if not isinstance(section, dict):
        msg = f"[tool.file_limits] in {pyproject_path} must be a table"
        raise TypeError(msg)
    max_lines = _require_positive_int(section.get("max_lines"), "max_lines")
    test_max_lines = _require_positive_int(section.get("test_max_lines"), "test_max_lines")
    raw_exclude = section.get("exclude", [])
    if not isinstance(raw_exclude, list) or not all(isinstance(x, str) for x in raw_exclude):
        msg = "[tool.file_limits].exclude must be a list of strings"
        raise ValueError(msg)
    return FileLimitsConfig(
        max_lines=max_lines,
        test_max_lines=test_max_lines,
        exclude=tuple(item.strip("/") for item in raw_exclude),
    )


def is_excluded(rel_path: Path, exclude: tuple[str, ...]) -> bool:
    posix = rel_path.as_posix()
    parts = rel_path.parts
    for entry in exclude:
        if "/" in entry:
            if posix == entry or posix.startswith(f"{entry}/"):
                return True
        elif entry in parts:
            return True
    return False


def is_test_file(rel_path: Path) -> bool:
    return (
        "tests" in rel_path.parts
        or rel_path.name.startswith("test_")
        or rel_path.name == "conftest.py"
    )


def count_physical_lines(path: Path) -> int:
    with path.open("rb") as fh:
        return sum(1 for _ in fh)


def _discover_via_git(root: Path, exclude: tuple[str, ...]) -> list[Path] | None:
    git_dir = root / ".git"
    git_bin = shutil.which("git")
    if not git_dir.exists() or git_bin is None:
        return None
    proc = subprocess.run(  # noqa: S603
        [git_bin, "ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", "*.py"],
        cwd=root,
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        return None
    files: set[Path] = set()
    for raw_bytes in proc.stdout.split(b"\0"):
        if not raw_bytes:
            continue
        rel = Path(raw_bytes.decode("utf-8", errors="surrogateescape"))
        full = root / rel
        if full.is_file() and not full.is_symlink() and not is_excluded(rel, exclude):
            files.add(rel)
    return sorted(files)


def _discover_via_walk(root: Path, exclude: tuple[str, ...]) -> list[Path]:
    files: list[Path] = []
    for dirpath, dirnames, filenames in os.walk(root):
        rel_dir = Path(dirpath).relative_to(root)
        dirnames[:] = [
            d
            for d in dirnames
            if not (Path(dirpath) / d).is_symlink() and not is_excluded(rel_dir / d, exclude)
        ]
        for filename in filenames:
            if not filename.endswith(".py"):
                continue
            full = Path(dirpath) / filename
            if full.is_symlink() or not full.is_file():
                continue
            rel = rel_dir / filename
            if not is_excluded(rel, exclude):
                files.append(rel)
    return sorted(files)


def discover_python_files(root: Path, exclude: tuple[str, ...]) -> list[Path]:
    git_files = _discover_via_git(root, exclude)
    if git_files is not None:
        return git_files
    return _discover_via_walk(root, exclude)


def check_files(
    root: Path,
    config: FileLimitsConfig,
    explicit_paths: list[str] | None = None,
) -> list[Violation]:
    if explicit_paths is not None:
        resolved_root = root.resolve()
        candidates: list[Path] = []
        for raw in explicit_paths:
            path = Path(raw)
            candidate = path if path.is_absolute() else root / path
            if candidate.is_symlink():
                continue
            resolved = candidate.resolve()
            if not resolved.is_file() or resolved.suffix != ".py":
                continue
            try:
                rel = resolved.relative_to(resolved_root)
            except ValueError:
                continue
            if not is_excluded(rel, config.exclude):
                candidates.append(rel)
        candidates = sorted(set(candidates))
    else:
        candidates = discover_python_files(root, config.exclude)

    violations: list[Violation] = []
    for rel in candidates:
        lines = count_physical_lines(root / rel)
        if is_test_file(rel):
            limit = config.test_max_lines
            kind = "test"
        else:
            limit = config.max_lines
            kind = "prod"
        if lines > limit:
            violations.append(Violation(path=rel, lines=lines, limit=limit, kind=kind))
    return violations


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        type=Path,
        default=ROOT,
        help="Repository root containing pyproject.toml (default: repository root)",
    )
    parser.add_argument(
        "paths",
        nargs="*",
        help="Optional Python file paths to check instead of scanning the full repository",
    )
    args = parser.parse_args(argv)

    root = args.root.resolve()
    config = load_config(root / "pyproject.toml")
    violations = check_files(root, config, args.paths or None)
    if violations:
        for item in sorted(violations, key=lambda v: (-v.lines, v.path.as_posix())):
            sys.stderr.write(
                f"{item.path.as_posix()}: {item.lines} lines exceeds "
                f"{item.kind} limit of {item.limit}\n"
            )
        sys.stderr.write(
            f"file_limits: {len(violations)} file(s) exceed line limits "
            f"(prod <= {config.max_lines}, test <= {config.test_max_lines})\n"
        )
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
