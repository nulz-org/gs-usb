# nulz-gsusb - Contributor and Agent Rules

Repository: `nulz-org/gs-usb`
Package: **`nulz-gsusb`** (pure-Python `pyusb` driver and hardware ISO-TP transport for `gs_usb` / `candleLight` USB-CAN adapters).

---

## Core Architectural Boundaries

1. **Pure User-Space Driver & Minimal Runtime Dependencies**:
   - Keep runtime dependencies minimal (`pyusb>=1.2.1` only; `libusb-package` remains an optional extra).
   - Never call `libusb_reset_device()` during normal enumeration, channel open, or recovery paths (avoids wedging macOS USB / VirtualHere ports).
   - Keep read-only device probing non-destructive so opening `channel > 0` never resets active sibling adapters.
   - Export all public API symbols consistently from `src/nulz_gsusb/__init__.py` (`__all__`).

2. **Firmware & Transport Safety**:
   - Maintain backward compatibility with stock `candleLight_fw` as well as optional `GS_CAN_FEATURE_BATCH_RX` and hardware ISO-TP (`0x50..0x52`) extensions.
   - Preserve bounded EP0 watchdog abandonment semantics on macOS so hung control transfers cannot trigger `libusb_close` use-after-free.

3. **File Size Hygiene**:
   - Respect `[tool.file_limits]` in `pyproject.toml` (`max_lines = 800`, `test_max_lines = 1500`), enforced by `scripts/check_file_limits.py`.

---

## Release & SemVer Policy

- `nulz-gsusb` follows [Semantic Versioning 2.0.0](https://semver.org/spec/v2.0.0.html):
  - While in `0.x`:
    - **MINOR** (`0.Y.0`): Backward-compatible public API additions, new firmware feature support, or significant behavioral upgrades (and breaking changes only when explicitly documented).
    - **PATCH** (`0.Y.Z`): Bug fixes, USB recovery/timing hardening, documentation, and build/CI maintenance.
  - Starting at `1.0.0`:
    - **MAJOR**: Breaking changes to public Python APIs or ISO-TP/bus contracts.
    - **MINOR**: Backward-compatible API or firmware feature additions.
    - **PATCH**: Backward-compatible bug fixes and maintenance.
- **Single-Version Parity**: Whenever bumping the version, update all three locations in the same commit/PR:
  1. `pyproject.toml` (`[project].version`)
  2. `src/nulz_gsusb/__init__.py` (`__version__`)
  3. `uv.lock` (regenerated via `uv lock`)
- **Mandatory `CHANGELOG.md` Maintenance**:
  - Maintain [`CHANGELOG.md`](CHANGELOG.md) in [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) format.
  - Every PR that introduces user-visible features, API/protocol changes, bug fixes, or a version bump must update `CHANGELOG.md` in the same PR.
  - Before cutting a release tag `vX.Y.Z`, move release entries from `## [Unreleased]` under `## [X.Y.Z] - YYYY-MM-DD` and update the comparison links at the bottom of `CHANGELOG.md`.
- **Release Flow**:
  - Merge the version-bumped PR (with updated `CHANGELOG.md`) into `master`.
  - Create and push an annotated Git tag `vX.Y.Z` on `master` matching `pyproject.toml` and `__version__`.
  - `.github/workflows/release.yml` validates tag/version parity and `origin/master` ancestry, runs static analysis, cross-platform tests, and wheel/sdist smoke tests, then publishes to PyPI via OIDC Trusted Publishing and creates the GitHub Release.

---

## Required Verification Gates

Run all gates locally before committing; the same checks run in `.github/workflows/ci.yml`:

| Gate | Command | Scope |
| --- | --- | --- |
| Static Analysis | `make check` | `ruff`, `ruff format --check`, `deptry`, `vulture`, `check_file_limits`, `actionlint`, `shellcheck`, `tombi`, strict `ty` |
| Unit Tests | `make test` (`uv run pytest`) | Full `gs_usb` bus, USB utility, and hardware ISO-TP test suite |
| Distribution Smoke Test | `make build` | Builds wheel and sdist and verifies isolated import + `__version__` parity |

---

## Code Style & Git Conventions

- Write all repository code, docstrings, comments, documentation, `CHANGELOG.md` entries, and commit messages in clean, neutral, professional English.
- Never commit or push directly to `master`. Always work on a dedicated feature branch (`feat/...`, `fix/...`, `chore/...`) and merge via a pull request.
- Use Conventional Commits: `type(scope): concise present-tense description` (for example, `fix(bus): serialize SET_INTERFACE recovery with Bulk OUT`).
- Do not include AI, model, or tool attribution trailers or footers in commits, code, PRs, or documentation.
