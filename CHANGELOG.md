# Changelog

All notable changes to this project are documented in this file.

This project uses semantic versioning with tags like `v0.1.0`. See
[`docs/release_process.md`](./docs/release_process.md) for the release process.

## Unreleased

### Changed

- Rev.1 rework (2026-12-02): use R69 = 15 kOhm, R72 = 6.8 kOhm and
  R73 = 10 kOhm, superseding the 20/6.8/10 and 51/68/22 kOhm configurations.
- Allow explicit current-limit setpoints up to 3.2 A, without implicit headroom
  or scaling: a 3 A request remains a nominal 3 A threshold. Users can select
  3.2 A to leave margin for a 3 A load. With neutral calibration, 3.2 A requires
  approximately 2.052 V at the DAC and 0.640 V across R73. Actual thresholds
  require board validation; use current calibration slope 1 and offset 0 for
  bring-up.
- Disable LM51772 cable drop compensation again after board testing showed
  that re-enabling it restored oscillations. USB CDC remains available;
  the 15/6.8/10 kOhm ISET scaling and explicit 3.2 A maximum are unchanged.
- Limit the requested output current to 3.2 A instead of 7 A. This configuration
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
