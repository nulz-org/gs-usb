# Changelog

All notable changes to `nulz-gsusb` are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- `AGENTS.md` with engineering verification gates, SemVer rules, and changelog maintenance policy.

## [0.1.1] - 2026-12-26

### Added
- Automated PyPI publishing via OIDC Trusted Publishing in `.github/workflows/release.yml`.
- Strict static analysis and quality gate suite (`ruff`, `ty`, `deptry`, `vulture`, `actionlint`, `shellcheck`, `tombi`, file limits, `pre-commit`, and locked `uv.lock`).

### Fixed
- Avoided platform-narrowed redundant `None` checks in `nulz_gsusb.usb_utils` for strict cross-platform type checking.

## [0.1.0] - 2026-12-21

### Added
- Initial native `pyusb` CAN bus driver (`NativeGsUsbBus`) for `gs_usb` / `candleLight` USB-CAN adapters without `libusb_reset_device()` calls.
- Opt-in adaptive Bulk IN frame batching (`GS_CAN_FEATURE_BATCH_RX`), macOS EP0 bounded control-transfer watchdog (`UsbControlTransferHungError`), and `SET_INTERFACE(0, 0)` recovery serialized with Bulk OUT writes.
- Hardware ISO 15765-2 (ISO-TP) transport (`CandleLightIsoTpTransport`) with MCU offload auto-detection (`GS_USB_BREQ_ISOTP_INFO`) and standalone or borrowed-bus ownership modes.

[Unreleased]: https://github.com/nulz-org/gs-usb/compare/v0.1.1...HEAD
[0.1.1]: https://github.com/nulz-org/gs-usb/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/nulz-org/gs-usb/releases/tag/v0.1.0
