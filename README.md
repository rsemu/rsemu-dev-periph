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

```toml
[dependencies]
rsemu-core = { version = "0.1", features = ["std"] }
rsemu-dev-periph = { version = "0.1", features = ["std"] }
```

A device family is used through `rsemu_core::machine::Catalog`:

```rust,ignore
let mut catalog = rsemu_core::machine::Catalog::new();
rsemu_dev_periph::register(&mut catalog)?;
```

Every component is a Cargo feature, with the same name as in `rsemu`. This
crate's own: `camera-png`, `dev-adp5587`, `dev-ak77xx`, `dev-axp192`, `dev-bq2560x`, `dev-bu21023`, `dev-camera`, `dev-cst3xx`, `dev-ft6x06`, `dev-gm65`, `dev-gt911`, `dev-i2c-bridge` …. A feature that names a component of another rsemu
crate turns that crate on with it. `std` is a default feature;
`--no-default-features` is the `no_std + alloc` build.

Depends on: `rsemu-core`, `rsemu-bus`.

## Developing

The rsemu crates are developed side by side, without a Cargo workspace. Clone
[rsemu-dev](https://github.com/rsemu/rsemu-dev) and run its `clone-all.sh` and
`gen-patch.py`: they check out every crate next to each other and write a
`.cargo/config.toml` in the parent directory whose `[patch.crates-io]` points
each `rsemu-*` dependency at its local checkout.

Design rules, provenance rules and commit conventions are rsemu's:
[CLAUDE.md](https://github.com/rsemu/rsemu/blob/master/CLAUDE.md).

## License

MIT. See [LICENSE](LICENSE).
