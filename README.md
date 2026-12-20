# rsemu-dev-periph

[![CI](https://github.com/rsemu/rsemu-dev-periph/actions/workflows/ci.yml/badge.svg)](https://github.com/rsemu/rsemu-dev-periph/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/rsemu-dev-periph.svg)](https://crates.io/crates/rsemu-dev-periph)
[![docs.rs](https://img.shields.io/docsrs/rsemu-dev-periph)](https://docs.rs/rsemu-dev-periph)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Small board peripherals for the rsemu emulator: PMICs, touch controllers, RTCs, cameras, keypads.

Part of [rsemu](https://github.com/rsemu/rsemu), a multiplatform emulator in
pure Rust built bottom-up on a generic framework. rsemu is split into one
crate per family (CPU cores, device families, buses, host frontends), each in
its own repository under [github.com/rsemu](https://github.com/rsemu), so a
program can depend on exactly the parts it runs. `rsemu` itself is the CLI and
browser frontend over all of them.

## Using it

Add these dependencies to `Cargo.toml`.

```toml
[dependencies]
rsemu-core = "0.2"
rsemu-dev-periph = { version = "0.2", features = ["dev-i2c-regfile"] }
```

Put this in `src/main.rs` and run `cargo run` to check the registered classes.

```rust
use rsemu_core::machine::Catalog;

fn main() -> rsemu_core::Result<()> {
    let mut catalog = Catalog::new();
    rsemu_dev_periph::register(&mut catalog)?;
    assert!(catalog.registry().get("i2c.regfile").is_some());
    Ok(())
}
```

Component features include `camera-png`, `dev-adp5587`, `dev-ak77xx`,
`dev-axp192`, `dev-bq2560x`, `dev-bu21023`, `dev-camera`, `dev-cst3xx`,
`dev-ft6x06`, `dev-gm65`, `dev-gt911`, `dev-i2c-bridge` and `dev-rotary-encoder`.

When wiring a board, these details affect what its firmware observes.

- A `goodix.gt911` lift reports zero contacts after the last finger leaves.
  The last coordinates remain readable until the next contact or reset.
  Wire the optional active-low reset to `rstn`. Use `int-mode = 0` for a
  rising-edge interrupt or leave it at 1 for a falling edge. The `address`
  property selects the I²C address independently of reset.
- A `camera.sensor` with `model = "ov2640"` starts in the sensor bank.
  Firmware can read the product ID at `0x0A` and `0x0B` before writing the
  bank selector at `0xFF`.
- Use `model = "sc031gs"` with `camera.sensor` for a SmartSens VGA
  monochrome source. The seven-bit SCCB address is `0x30`. Send register
  addresses high byte first. Read the ID `0x0031` at `0x3107`–`0x3108`.
  Write 1 to `0x0100` to start the stream and 0 to stop it. The four
  high-byte-first pairs at `0x3208`, `0x320a`, `0x3210` and `0x3212` set
  width, height, vertical start and horizontal start. The model takes
  `(4, 4)` as the active image origin. The named DVP port carries one
  full-range byte per pixel from the selected scene. The
  [Espressif sensor library](https://github.com/espressif/esp32-camera/tree/823cf9d4056e47a926a095d9f7a3a250a9ee99cd/sensors)
  documents the register assignments. Sync polarity and blanking timing
  are approximations. The analogue readout window, strobe, exposure,
  MIPI and start-up delay are unmodelled. Use `camera::Model::all()` or
  `camera::Model::names()` to enumerate all models. The fixed-size
  `Model::ALL` and `MODEL_NAMES` arrays retain the six original sensors
  for compatibility.
- Connect `rotary.encoder` outputs `a`, `b` and optionally `push` to pulled-up
  GPIO inputs. With a 1 kHz clock and `edge-ticks = 2`, each detent takes
  four transitions spaced 2 ms apart.
The only default feature is `std`. See [Cargo.toml](Cargo.toml) for the full
feature list. For a `no_std` build with `alloc`, set `default-features = false`
on both dependencies and keep the component features you need.

The rsemu dependencies declared by this crate are `rsemu-core`, `rsemu-bus`.

### XPT2046 touch on an ESP32-2432S028R

Enable `dev-xpt2046`. With an `esp32.gpio` object named `gpio`, the CYD
pinout supports software SPI. These calibration values are examples.

```text
object tp "xpt.xpt2046" {
  width = 320, height = 240, touch = "glass", pressure = 1501
  x-min = 235, x-max = 3800, y-min = 3670, y-max = 225
}
wire gpio.out25 -> tp.sck
wire gpio.out32 -> tp.mosi
wire gpio.out33 -> tp.cs { pull = "up" }
wire tp.miso -> gpio.in39
wire tp.penirq -> gpio.in36
```

For a named SPI bus, set `bus = "spi2", cs = 0` and wire only `penirq`.
A left-button press supplies display coordinates and the configured pressure.
Embedders can use `xpt2046::touch::open(&hosts, "glass")?` and call
`panel.set(x, y, pressure)` with a pressure from 0 (released) to 4095.
The controller chooses Z1 and Z2 so `4095 + Z1 - Z2` recovers the input.
Set `swap-xy = true` to exchange the axes before calibration. Reverse an
endpoint pair to mirror that axis. The model assumes an ideal reference
with instantaneous settling and no analog noise.

### ST8034 smartcard interface

Enable `dev-st8034` for `st.st8034`. Give the microcontroller USART and
the card separate UART links. In this STM32 example `gpioc`, `gpiog`
and the card device `se` belong to the board. The card uses end B of
the link named `contact` and responds to the rising edge of `rst`.

```text
osc slot_tick = 10000000 Hz
object usart2 "st.usart" {
  clock = slot_tick, timing = "brr", link = "reader", smartcard-echo = true
}
object slot "st.st8034" {
  clock = slot_tick, clock-hz = 10000000, clkin-hz = 4000000
  variant = "st8034hn", link = "reader", card = "contact"
}
wire gpioc.p5 -> slot.cmdvccn { pull = "up" }
wire gpiog.p10 -> slot.rstin { pull = "down" }
wire slot.offn -> gpioc.in2 { pull = "up" }
wire slot.rst -> se.rst-pin { pull = "down" }
```

A card is present at startup unless `present = false`. Drive `presn` low
or `pres` high for insertion. A falling `cmdvccn` starts activation. The
`vcc`, `io-enable`, `clk` and `rst` outputs follow the contact sequence.
Raise `fault` to simulate a session fault. Removal or a fault stops traffic
and brings the contacts down in reverse order. Raise `cmdvccn` before retrying.

With a physical clock wire, omit `clkin-hz` and connect `clkin`. On the HN,
`clkdiv1` and `clkdiv2` select ÷8, ÷4, ÷1 and ÷2 for 00, 01, 10 and 11.
The default is undivided. `vcc-sel1` low selects 1.8 V. Otherwise
`vcc-sel2` (also `vcc-sel`) selects 3 V low or 5 V high. The HN relays
`aux1uc` to `aux1` and `aux2uc` to `aux2` in either direction. Use pull-ups
on both ends. With `variant = "st8034at"`, `clkdiv` high halves the clock.
The AT selects 5 V after at least 30 ms of high `cmdvccn` and 3 V otherwise.

The bridge handles whole characters. The USART supplies timing and echo,
and the card supplies its ATR and protocol. Analog supply behavior and
fault detection thresholds are outside the model.

## Developing

Clone [rsemu-dev](https://github.com/rsemu/rsemu-dev) and run these commands
from its root.

```sh
./clone-all.sh
cd crates/rsemu-dev-periph
cargo test --all-features
```

The script checks out the crates side by side and writes
`crates/.cargo/config.toml`. Run Cargo inside the crate directory to use
the local dependencies. Each checkout has its own Git history.

See [the project guidelines](https://github.com/rsemu/rsemu/blob/master/CLAUDE.md)
for design rules, source provenance and commit conventions.

## License

MIT. See [LICENSE](LICENSE).
