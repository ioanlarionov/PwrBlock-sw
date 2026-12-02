# Changelog

All notable changes to this project are documented in this file.

This project uses semantic versioning with tags like `v0.1.0`. See
[`docs/release_process.md`](./docs/release_process.md) for the release process.

## Unreleased

### Changed

- Rev.1 cable-drop-compensation-off fork (2026-12-02): update external
  current-limit scaling for R69 = 20 kOhm, R72 = 6.8 kOhm and R73 = 10 kOhm.
  This supersedes the 51/68/22 kOhm rework: the lower R73 increases Q4
  gate-drive headroom, and the divider has lower output impedance. With a
  20 mOhm shunt, a 3 A setpoint requires approximately 2.365 V at the DAC and
  0.600 V across R73. Nominal analog full scale is 3.172 A; operation at 3 A
  still requires board validation. USB CDC remains available.
- Limit the requested output current to 3 A instead of 7 A. This configuration
  requires the reworked ISET divider; existing current calibration should be
  checked again on the board.

### Added

- Enable watchdog with 4 second timeout, feed on IDLE thread.
- USB host port selection: PLD by default, PC when PC VBUS is present.

## v0.1.0

Initial public test release.

### Added

- GitHub Actions firmware build workflow.
- Automated GitHub Releases for `v*` tags.
- Docker-based CI build environment.
- Release artifacts for `release-tmc` and `release-cdc` presets.
- SHA-256 checksum file for release artifacts.
- GitHub artifact attestations for release artifacts.
- Automated release notes grouped by pull request labels.
- Root `VERSION` file used as the default firmware version.

### Changed

- Firmware `*IDN?` version now comes from the build-time `FIRMWARE_VERSION`
  definition instead of a hardcoded SCPI value.
- Release builds created from Git tags use the tag value without the leading `v` as the firmware version.
