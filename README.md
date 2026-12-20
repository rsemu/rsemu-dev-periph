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
- A `camera.sensor` with `model = "ov2640"` starts in the sensor bank.
  Firmware can read the product ID at `0x0A` and `0x0B` before writing the
  bank selector at `0xFF`.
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
