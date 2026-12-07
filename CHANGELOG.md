# Changelog

All notable changes to this project are documented in this file.

This project uses semantic versioning with tags like `v0.1.0`. See
[`docs/release_process.md`](./docs/release_process.md) for the release process.

## Unreleased

### USB hub

- Initialize USB2422 on I2C1 (SMBus address 0x2C) before task startup.
  Hold PC6 reset until the bus is idle, load the complete ROM-equivalent
  configuration in counted SMBus blocks, then issue USB_ATTACH. Keep the hub
  in reset on an I2C failure; direct USB port selection remains available.
  This supersedes releasing PC6 immediately during GPIO initialization.

### Changed

- Use LM51772 DIV10 (1-24 V, 10 mV steps) for the CC stability A/B test.
  Keep the hardware divider and voltage encoding in sync on output toggles.
  Preserve disabled cable drop compensation and the 280 mA shunt boundary.
- Select the 220 mOhm shunt through the 280 mA user setpoint (inclusive),
  instead of a calibrated 300 mA threshold. Higher setpoints use 20 mOhm.
  Keep calibrated DAC scaling and cable drop compensation disabled.
- Disable LM51772 cable drop compensation for the CC stability A/B test.
  Preserve USB CDC, PC6 reset release, current calibration and shunt selection.
- Release USB hub reset on PC6 during GPIO initialization by setting its
  output latch high before enabling the output. Preserve this setting in CubeMX.
- Lower the minimum current-limit setpoint to 50 mA for low-range CDC bench
  tests. This makes the 220 mOhm shunt and gain 0.25 reachable; the range
  threshold still uses the calibrated current setpoint. Keep the startup
  default at 500 mA and the maximum at 3.2 A. SCPI reports the new minimum.
- Rev.1 rework (2026-12-02): use R69 = 15 kOhm, R72 = 6.8 kOhm and
  R73 = 10 kOhm, superseding the 20/6.8/10 and 51/68/22 kOhm configurations.
- Allow explicit current-limit setpoints up to 3.2 A, without implicit headroom
  or scaling: a 3 A request remains a nominal 3 A threshold. Users can select
  3.2 A to leave margin for a 3 A load. With neutral calibration, 3.2 A requires
  approximately 2.052 V at the DAC and 0.640 V across R73. Actual thresholds
  require board validation; use current calibration slope 1 and offset 0 for
  bring-up.
- CDC bench build for R112 = 5 kOhm: enable cable drop compensation and
  select gain 0.25 for the 220 mOhm shunt or 2 for the 20 mOhm shunt.
  The existing calibrated 300 mA threshold selects both shunt and gain.
  Lower gain before selecting the larger shunt; raise gain after selecting
  the smaller shunt. Startup preserves this range-dependent gain.
  This supersedes the CDC-off workaround; stability on both ranges still
  requires bench validation. ISET scaling and the 3.2 A maximum are unchanged.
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
