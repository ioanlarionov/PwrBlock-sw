# Changelog

All notable changes to this project are documented in this file.

This project uses semantic versioning with tags like `v0.1.0`. See
[`docs/release_process.md`](./docs/release_process.md) for the release process.

## Unreleased

### Changed

- Rev.1 CDC-off fork: update the external current-limit DAC divider coefficient
  for the R69 rework from 160 kOhm to 51 kOhm (R72 remains 68 kOhm and R73 remains
  22 kOhm). With a 20 mOhm shunt, a 3 A setpoint now requires 2.31 V instead of
  4.43 V, within the 2.5 V DAC range. The nominal analog full scale is 3.247 A.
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
