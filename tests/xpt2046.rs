//! Exercise named SPI, the frontend pointer hook, PENIRQ and touch replay.
#![cfg(feature = "dev-xpt2046")]

mod common;

use std::sync::Arc;

use rsemu_bus::spi::{ChipSelect, SpiBus, buses};
use rsemu_core::clock::GlobalTime;
use rsemu_core::device::ResetKind;
use rsemu_core::host::input::{InputEvent, InputSink, open_sinks};
use rsemu_core::machine::{Machine, build};
use rsemu_core::record::Recorder;
use rsemu_dev_periph::xpt2046::touch;

const BOARD: &str = r#"
machine "touch" {
  object tp "xpt.xpt2046" {
    touch = "glass", bus = "spi2", cs = 3, pressure = 1501
    x-min = 235, x-max = 3800, y-min = 3670, y-max = 225
  }
  object edge "wire.level-to-edge" { edge = "falling" }
  wire tp.penirq -> edge.in { pull = "up" }
}
"#;

struct Board {
    machine: Machine,
    spi: Arc<SpiBus>,
    pointer: Arc<dyn InputSink>,
}

impl Board {
    fn new(recorder: Arc<Recorder>) -> Self {
        let catalog = common::catalog();
        let opts = catalog.build_options();
        let hosts = &opts.realize.hosts;
        let panel = touch::open(hosts, "glass").unwrap();
        recorder
            .register(touch::channel("glass"), touch::sink(&panel))
            .unwrap();
        let mut machine = build("tp.machine", BOARD, catalog.registry(), &opts).unwrap();
        let spi = buses::get(hosts, "spi2").unwrap().unwrap();
        let sinks = open_sinks(catalog.hooks().input(), hosts);
        assert_eq!(sinks.len(), 1);
        machine.set_recorder(recorder).unwrap();
        machine.reset(ResetKind::Cold);
        machine.sweep();
        Self {
            machine,
            spi,
            pointer: sinks[0].clone(),
        }
    }

    fn adc(&self, command: u32) -> u32 {
        self.spi.select(Some(ChipSelect(3)));
        self.spi.transfer(command);
        let raw = (self.spi.transfer(0) << 8) | self.spi.transfer(0);
        self.spi.select(None);
        raw >> 3
    }

    fn down(&self) -> bool {
        self.machine.nets()[0].wire().resolve_net().is_low()
    }
}

#[test]
fn a_frontend_pointer_drives_the_four_calibration_targets() {
    let board = Board::new(Arc::new(Recorder::recording()));
    assert!(!board.down());
    for (x, y, raw) in [
        (0, 0, (235, 3670)),
        (319, 0, (3800, 3670)),
        (0, 239, (235, 225)),
        (319, 239, (3800, 225)),
    ] {
        board
            .pointer
            .deliver(InputEvent::Pointer { x, y, buttons: 1 });
        assert!(board.down());
        assert_eq!(4095 + board.adc(0xb0) - board.adc(0xc0), 1501);
        assert_eq!((board.adc(0xd0), board.adc(0x90)), raw);
        board
            .pointer
            .deliver(InputEvent::Pointer { x, y, buttons: 0 });
        assert!(!board.down());
    }
}

#[test]
fn a_recorded_touch_and_pressure_replay_on_the_spi_bus() {
    let recorder = Arc::new(Recorder::recording());
    let mut first = Board::new(recorder.clone());
    let duration = GlobalTime::from_nanos(1_000_000);
    recorder
        .post(&touch::channel("glass"), &touch::movement(45, 21, 2507))
        .unwrap();
    first.machine.run_for(duration).unwrap();
    let mut replay = Board::new(Arc::new(Recorder::replaying(recorder.log())));
    replay.machine.run_for(duration).unwrap();
    for board in [&first, &replay] {
        assert!(board.down());
        assert_eq!(4095 + board.adc(0xb0) - board.adc(0xc0), 2507);
    }
    assert_eq!(
        first.machine.state_hash().unwrap(),
        replay.machine.state_hash().unwrap()
    );
}
