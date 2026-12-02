# Changelog

All notable changes to this project are documented in this file.

This project uses semantic versioning with tags like `v0.1.0`. See
[`docs/release_process.md`](./docs/release_process.md) for the release process.

## Unreleased

### Changed

- Rev.1 rework (2026-12-02): use R69 = 15 kOhm, R72 = 6.8 kOhm and
  R73 = 10 kOhm, superseding the 20/6.8/10 and 51/68/22 kOhm configurations.
- Add 6.67% headroom to external current-limit thresholds across the setpoint
  range, after calibration, with a separate 3.2 A hardware threshold ceiling.
  The user-facing maximum remains 3 A; with neutral calibration this requests
  a nominal 3.2 A threshold (DAC approximately 2.052 V, R73 0.640 V).
  Internal I2C current-limit scaling is unchanged. Actual thresholds require
  board validation; use current calibration slope 1 and offset 0 for bring-up.
- Re-enable LM51772 cable drop compensation with the existing 250 mV gain.
  This is independent of the USB CDC interface, which remains available.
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
