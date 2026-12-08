# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added


### Changed


### Fixed


### Removed


## [v0.4.0] - 2026-12-07

### Added

- `RawMutex` implements `mutex_traits::ConstInit` and `mutex_traits::ScopedRawMutex`. (#7011)
- `NonReentrantMutex::as_mut_unchecked` returns the protected data without taking the lock. (#6919)
- `GenericRawMutex` implements `mutex_traits::ScopedRawMutex`. (#6584)
- Initial H4 support (#6297)

### Changed

- MSRV is now 1.100.0. (#6864)
- On ESP32, critical sections no longer mask level-4 and level-5 interrupts. (#6821)
- On multi-core chips, static mutexes are placed in `.bss` instead of `.data`. (#6582)
- Applied Zcmp workaround for ESP32-S31 (#6332)

### Removed

- Support for embassy-sync 0.6 and 0.7. (#6880)

## [v0.3.0] - 2026-08-24

### Added

- Initial ESP32-P4 (chip revision v3.0+) support (#5400, #5523)
- Add ESP32-S31 support (#5922)

### Changed

- updated defmt to 1.1 (#5752)

## [v0.2.1] - 2026-04-16

### Added

- Initial ESP32-C5 support (#4859)
- Initial ESP32-C61 support (#5187)
- Added support for embassy-sync 0.8 (#5249)

### Changed

- Added `#[inline]` attributes to ensure better codegen (#4627)

## [v0.1.1] - 2025-10-30

## [v0.1.0] - 2025-10-13

### Added

- Initial release (#4023)

[v0.1.0]: https://github.com/esp-rs/esp-hal/releases/tag/esp-sync-v0.1.0
[v0.1.1]: https://github.com/esp-rs/esp-hal/compare/esp-sync-v0.1.0...esp-sync-v0.1.1
[v0.2.1]: https://github.com/esp-rs/esp-hal/compare/esp-sync-v0.1.1...esp-sync-v0.2.1
[v0.3.0]: https://github.com/esp-rs/esp-hal/compare/esp-sync-v0.2.1...esp-sync-v0.3.0
[v0.4.0]: https://github.com/esp-rs/esp-hal/compare/esp-sync-v0.3.0...esp-sync-v0.4.0
[Unreleased]: https://github.com/esp-rs/esp-hal/compare/esp-sync-v0.4.0...HEAD
