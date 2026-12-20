# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

`rsemu-dev-periph` was split out of [`rsemu`](https://github.com/rsemu/rsemu) after
rsemu 0.0.29. For the history of this code before 0.1.0, see
[rsemu's changelog](https://github.com/rsemu/rsemu/blob/master/CHANGELOG.md).

## [Unreleased]
## [0.2.12](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.11...v0.2.12) - 2026-12-20

### Added

- *(camera)* model SC031GS identification, crop and monochrome streaming
## [0.2.11](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.10...v0.2.11) - 2026-12-20

### Fixed

- *(dev-gt911)* keep the reset input alive after wiring
## [0.2.10](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.9...v0.2.10) - 2026-12-20

### Added

- *(dev-gt911)* support active-low reset and board interrupt mode

### Fixed

- *(dev-camera)* distinguish OV2640 VSYNC pulses from vertical blanking
## [0.2.9](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.8...v0.2.9) - 2026-12-20

### Added

- *(keypad)* model buttons tied to a supply common
- *(st8034)* bridge a smartcard USART and a board-provided card
## [0.2.8](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.7...v0.2.8) - 2026-12-20

### Added

- *(camera)* encode scaled OV2640 scenes as baseline 4:2:2 JPEG
- *(xpt2046)* emulate resistive touch over SPI and GPIO
## [0.2.7](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.6...v0.2.7) - 2026-12-20

### Added

- *(bq27520)* model the TI BQ27520-G4 I2C battery gauge
## [0.2.6](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.5...v0.2.6) - 2026-12-20

### Added

- *(cst816s)* report single touches, pulse IRQ and sleep between taps
## [0.2.5](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.4...v0.2.5) - 2026-12-20

### Added

- *(rotary)* clock quadrature detents and a push switch from a named dial

### Fixed

- *(camera)* select the OV2640 sensor bank at reset
- *(gt911)* retain the last point records after a lift

### Other

- explain the touch, camera and dial board behavior
## [0.2.4](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.3...v0.2.4) - 2026-12-20

### Fixed

- *(drv2624)* preserve completion during an I2C status read
## [0.2.3](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.2...v0.2.3) - 2026-12-13

### Other

- build device dependencies only for the components that need them
- publish releases using crates.io trusted publishing
- import device dependencies directly
- align contributor guidance with the split repositories
- show a runnable catalog example and the local checkout layout
## [0.2.2](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.1...v0.2.2) - 2026-12-13

### Added

- *(machine)* register the family version with the catalog
- expose the crate version for snapshot metadata
- *(dev-periph)* add timed DRV2624 haptics and register both I2C peripherals
- *(dev-stwlc32)* model a Qi receiver on I2C

### Other

- require rsemu-core 0.2.3 for versioned registration
## [0.2.1](https://github.com/rsemu/rsemu-dev-periph/compare/v0.2.0...v0.2.1) - 2026-12-12

### Other

- move the FT6x06 and keypad replay tests from rsemu
- point the usage snippet at the 0.2 series
## [0.2.0](https://github.com/rsemu/rsemu-dev-periph/compare/v0.1.0...v0.2.0) - 2026-12-11

### Added

- *(dev-camera)* area-averaged scaling and the OVM7690 scaler's input window
- *(dev-npm1300)* a Nordic nPM1300 power-management IC on I2C

### Fixed

- *(dev-camera)* hold a wired resetb in reset from the start
- *(dev-i2c-bridge)* catch the target up at every START, not only at a stretch
- *(dev-camera)* keep the pwdn/resetb sink alive for the wire that holds it

### Other

- start the 0.2 series with rsemu-core 0.2
- ask for every rsemu crate at 0.2
## [0.1.0](https://github.com/rsemu/rsemu-dev-periph/releases/tag/v0.1.0) - 2026-12-09

### Added

- First release as a crate of its own, split out of [rsemu](https://github.com/rsemu/rsemu) (`docs/split/design.md`, Phase B). The code's history is rsemu's: see its changelog.
