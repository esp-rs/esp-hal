# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added


### Changed


### Fixed


### Removed


## [v0.21.0] - 2026-12-07

### Added

- The `log-04` feature, which prints the panic report through `log`. (#6876)
- Initial H4 support (#6297)

### Changed

- The `println` feature is deprecated. (#6876)
- MSRV is now 1.100.0. (#6864)
- The `riscv` and `xtensa-lx` dependencies are now only built with the `panic-handler` feature. (#6864)

## [v0.20.0] - 2026-08-25

### Added

- Initial ESP32-P4 (chip revision v3.0+) support (#5400)
- Add ESP32-S31 support (#5922)

### Changed

- updated defmt to 1.1 (#5752)

### Fixed

- Xtensa: Fixed an issue that could corrupt a register value (#6027)

## [v0.19.0] - 2026-04-16

### Added

- Initial ESP32-C5 support (#4859, #4866)
- Made `Backtrace` and `BacktraceFrame` implement `Clone` (#5089)
- Initial ESP32-C61 support (#5187)

## [v0.18.1] - 2025-10-30

## [v0.18.0] - 2025-10-13

### Changed

- `exception-handler` now panics. (#3838)
- Only halt cores in panics when `halt-cores` feature is enabled. (#4010)
- It is no longer possible to select multiple halt method features (`halt-cores`, `custom-halt`, `semihosting`) (#4012)
- RISC-V: If stack-frames are not enabled the panic-handler will now emit a stack dump (#4189)

### Removed

- the `exception-handler` feature got removed (#3887)

## [v0.17.0] - 2025-07-16

### Removed

- Removed support for ESP32-P4 (#3754)

## [v0.16.0] - 2025-06-03

### Added

- The length of the stack trace can now be configured using `ESP_BACKTRACE_CONFIG_BACKTRACE_FRAMES` (#3271)
- `Backtrace` and `BacktraceFrame` types. (#3280)

### Changed

- The `arch::backtrace` function now returns a `Backtrace` struct (#3280)
- Bump Rust edition to 2024, bump MSRV to 1.86. (#3391, #3560)
- Update `defmt` to 1.0 (#3416)

### Fixed

- Stack traces no longer stop at recursive functions (#3270)
- ESP32/S2/S3: Fixed an issue where the backtrace wasn't correctly captured in some cases (#3272)

## [0.15.1] - 2025-02-24

### Fixed

- `PanicInfo` is now printed natively by `defmt` (#3112)

## 0.15.0 - 2025-01-15

### Changed

- Bump MSRV to 1.84 (#2951)

## 0.14.2 - 2024-10-10

### Fixed

- Fix build when not using `panic-handler` (#2257)

## 0.14.1 - 2024-09-06

### Changed

- Print a more helpful message in case of a `Cp0Disabled` exception (#2061)

## 0.14.0 - 2024-08-29

### Added

- Add custom-pre-backtrace feature (#1822)

### Changed

- Improve panic message printing (#1823)

## 0.13.0 - 2024-07-16

## 0.12.2 - 2024-07-15

### Changed

- Remove build script check for `nightly-2024-06-12` (#1788)

## 0.12.1 - 2024-06-19

### Fixed

- Fix compilation for nightly after 2024-06-12. (#1681)
- Only prints float registers on targets which have them. (#1690)

[0.15.1]: https://github.com/esp-rs/esp-hal/releases/tag/esp-backtrace-v0.15.1
[v0.16.0]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.15.1...esp-backtrace-v0.16.0
[v0.17.0]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.16.0...esp-backtrace-v0.17.0
[v0.18.0]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.17.0...esp-backtrace-v0.18.0
[v0.18.1]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.18.0...esp-backtrace-v0.18.1
[v0.19.0]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.18.1...esp-backtrace-v0.19.0
[v0.20.0]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.19.0...esp-backtrace-v0.20.0
[v0.21.0]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.20.0...esp-backtrace-v0.21.0
[Unreleased]: https://github.com/esp-rs/esp-hal/compare/esp-backtrace-v0.21.0...HEAD
