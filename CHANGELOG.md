# Changelog

## 0.2.0 (2026-12-02)

### Breaking

- `start` is an `unsafe fn`: it writes to the Bluetooth controller's memory, which its `ble`
  argument stands for but cannot prove. Its contract is in its `# Safety` section.
- `Config`, `Next` and `Fault` are `#[non_exhaustive]`. Build a `Next` with `Next::new` rather
  than a struct literal; match `Fault` with a wildcard arm.

### Added

- `Next::new`.
- `Fault` implements `Display` and `core::error::Error`.
- Licensed under MIT or Apache-2.0, at your option (was MIT only).

### Changed

- esp-hal's `unstable` feature is no longer turned on: nothing here needs it, and a library
  that turns it on imposes it on every firmware.
- `rust-version` is 1.95, esp-hal's own floor (was 1.100).

## 0.1.0 (2026-12-02)

First release.
