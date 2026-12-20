//! The fuel gauge on a real I2C bus, with the two outputs a board can wire.
#![cfg(feature = "dev-bq27520")]

mod common;

use std::sync::Arc;

use rsemu_bus::i2c::{Ack, Address, Direction, I2cBus, buses};
use rsemu_core::clock::GlobalTime;
use rsemu_core::device::ResetKind;
use rsemu_core::machine::{Machine, build};

const BOARD: &str = r#"
machine "battery" {
  osc tick = 1000 Hz
  object gauge "ti.bq27520-g4" {
    bus = "i2c2", voltage = 3700, charge = 16, capacity = 1000
    current = -3600, temperature = 25, clock = tick, clock-hz = 1000
  }
  object soc "wire.level-to-edge" { edge = "falling" }
  object low "wire.level-to-edge" { edge = "rising" }
  wire gauge.soc-int -> soc.in { pull = "up" }
  wire gauge.bat-low -> low.in
}
"#;

fn board() -> (Machine, Arc<I2cBus>) {
    let catalog = common::catalog();
    let options = catalog.build_options();
    let bus = buses::open(&options.realize.hosts, "i2c2").unwrap();
    let mut machine = build("battery.machine", BOARD, catalog.registry(), &options).unwrap();
    machine.reset(ResetKind::Cold);
    machine.sweep();
    (machine, bus)
}

const GAUGE: Address = Address::Seven(0x55);

fn read(bus: &I2cBus, reg: u8) -> u16 {
    assert_eq!(bus.start(GAUGE, Direction::Write), Ack::Ack);
    assert_eq!(bus.write(reg), Ack::Ack);
    assert_eq!(bus.start(GAUGE, Direction::Read), Ack::Ack);
    let word = u16::from_le_bytes([bus.read(Ack::Ack), bus.read(Ack::Nack)]);
    bus.stop();
    word
}

#[test]
fn the_host_can_identify_the_gauge_and_read_the_battery() {
    let (_machine, bus) = board();
    assert_eq!(bus.start(Address::Seven(0x54), Direction::Write), Ack::Nack);
    bus.stop();
    assert_eq!(bus.start(GAUGE, Direction::Write), Ack::Ack);
    for byte in [0x00, 0x01, 0x00] {
        assert_eq!(bus.write(byte), Ack::Ack);
    }
    bus.stop();
    assert_eq!(read(&bus, 0x00), 0x0520);
    assert_eq!(read(&bus, 0x08), 3700);
    assert_eq!(read(&bus, 0x14) as i16, -3600);
    assert_eq!(read(&bus, 0x20), 16);
}

#[test]
fn a_percent_change_pulses_soc_int_and_bat_low_tracks_soc1_across_restore() {
    let (mut machine, bus) = board();
    let ms = |n: u64| GlobalTime::from_nanos(n * 1_000_000);
    let lines = |m: &Machine| {
        let high = |i: usize| m.nets()[i].wire().resolve_net().is_high();
        (high(0), high(1))
    };
    assert_eq!(lines(&machine), (true, false));
    // 3600 mA draws one mAh per second. At 150 mAh both SOC and SOC1 change.
    machine.run_for(ms(9999)).unwrap();
    assert_eq!(read(&bus, 0x10), 151);
    assert_eq!(lines(&machine), (true, false));
    // Sample halfway through the one-millisecond pulse.
    machine.run_for(GlobalTime::from_nanos(1_500_000)).unwrap();
    assert_eq!(read(&bus, 0x20), 15);
    assert_ne!(read(&bus, 0x0a) & 4, 0);
    assert_eq!(lines(&machine), (false, true));
    let bytes = machine.save().unwrap();
    let (mut restored, restored_bus) = board();
    restored.load(&bytes).unwrap();
    assert_eq!(lines(&restored), (false, true));
    restored.run_for(ms(1)).unwrap();
    assert_eq!(lines(&restored), (true, true));
    assert_eq!(read(&restored_bus, 0x10), 150);
}
