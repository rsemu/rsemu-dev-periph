//! Exercise the receiver through a named I²C bus and the board pins.

use super::*;
use crate::core::device::Deferred;
use crate::core::hosts::HostObjects;
use crate::core::space::RequesterId;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Wire;
use alloc::vec::Vec;

const ADDR: Address = Address::Seven(0x61);

fn receiver(props: Props) -> (Stwlc32, Arc<I2cBus>) {
    let hosts = Arc::new(HostObjects::new());
    let bus = buses::open(&hosts, "i2c2").unwrap();
    let props = props.with("bus", "i2c2").with_hosts(hosts.clone());
    let chip = Stwlc32::new(&props).unwrap();
    let mut deferred = Deferred::new();
    let mut ctx = RealizeCtx::new("qi", RequesterId(1), &mut deferred, &hosts);
    chip.realize(&mut ctx).unwrap();
    (chip, bus)
}

fn select(bus: &I2cBus, addr: u16) {
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Ack);
    for byte in addr.to_be_bytes() {
        assert_eq!(bus.write(byte), Ack::Ack);
    }
}

fn write(bus: &I2cBus, addr: u16, bytes: &[u8]) {
    select(bus, addr);
    for &byte in bytes {
        assert_eq!(bus.write(byte), Ack::Ack);
    }
    bus.stop();
}

fn read<const N: usize>(bus: &I2cBus, addr: u16) -> [u8; N] {
    select(bus, addr);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Ack);
    let bytes = ::core::array::from_fn(|i| bus.read(if i + 1 == N { Ack::Nack } else { Ack::Ack }));
    bus.stop();
    bytes
}

#[test]
fn the_board_poll_sees_a_pad_arrive_and_leave() {
    let (chip, bus) = receiver(
        Props::new()
            .with("vrect-mv", 5840u64)
            .with("vout-mv", 5125u64)
            .with("iout-ma", 833u64)
            .with("frequency-khz", 131u64)
            .with("temperature-c", 34u64)
            .with("ntc", 0x1234u64),
    );
    // The six individual reads, status check and command in rsemu/rsemu#250.
    let poll = || {
        let values =
            [0x92, 0x94, 0x96, 0x98, 0x9a, 0x9c].map(|reg| u16::from_le_bytes(read(&bus, reg)));
        let [status] = read(&bus, 0x8c);
        write(&bus, 0x90, &[1]);
        (values, status)
    };
    assert_eq!(poll(), ([0; 6], 0));
    chip.set_pad_present(true);
    assert_eq!(poll(), ([5840, 5125, 833, 34, 131, 0x1234], 0x40));
    chip.set_pad_present(false);
    assert_eq!(poll(), ([0; 6], 0));
}

#[test]
fn address_pointer_and_identification_follow_the_i2c_protocol() {
    let (_, bus) = receiver(Props::new());
    assert_eq!(bus.start(Address::Seven(0x60), Direction::Read), Ack::Nack);
    bus.stop();
    assert_eq!(
        read::<15>(&bus, 0),
        [0x26, 0, 3, 0, 0x61, 0, 0, 0, 0, 0, 0, 0, 7, 0, 2]
    );
    write(&bus, 0, &[0xff, 0xff]);
    assert_eq!(read::<2>(&bus, 0x0100), [0, 0], "both address bytes matter");
    assert_eq!(
        read::<3>(&bus, 0xffff),
        [0, 0x26, 0],
        "16-bit pointer wraps"
    );
    select(&bus, 4);
    bus.stop();
    // An incomplete pointer must not overwrite the last complete one.
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Ack);
    bus.write(0x12);
    bus.stop();
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Ack);
    assert_eq!(bus.peek(), 0x61);
    assert_eq!(bus.peek(), 0x61);
    assert_eq!(bus.read(Ack::Ack), 0x61);
    assert_eq!(bus.read(Ack::Nack), 0);
    bus.stop();
}

#[test]
fn commands_gate_the_output_and_enb_disables_reception() {
    let (chip, bus) = receiver(Props::new().with(PAD_PIN, true).with("auto-enable", false));
    assert_eq!(read::<2>(&bus, 0x8c), [0x80, 8]);
    assert_eq!(read::<6>(&bus, 0x92), [0x7c, 0x15, 0, 0, 0, 0]);
    write(&bus, 0x90, &[1]);
    assert_eq!(read::<1>(&bus, 0x90), [0]);
    assert_eq!(read::<4>(&bus, 0x94), [0x88, 0x13, 0xf4, 1]);
    write(&bus, 0x90, &[3]);
    assert_eq!(chip.register(0x8c), 0x40, "simultaneous on/off ignored");
    write(&bus, 0x90, &[2]);
    assert_eq!(read::<4>(&bus, 0x94), [0; 4]);
    let id = WireId::new(1);
    let enb = chip.sink(ENB_PIN, &[id]).unwrap();
    enb.sink.set_level(id, enb.line, Level::High);
    write(&bus, 0x90, &[1]);
    assert_eq!(read::<12>(&bus, 0x92), [0; 12]);
    enb.sink.set_level(id, enb.line, Level::Low);
    assert_eq!(read::<2>(&bus, 0x8c), [0x80, 8]);
}

#[test]
fn interrupts_latch_independently_of_the_mask_and_clear_by_writing_ones() {
    let (chip, bus) = receiver(Props::new());
    let id = WireId::new(1);
    let pad = chip.sink(PAD_PIN, &[id]).unwrap();
    let irq = WireSource::new(Wire::builder().source(id).build_shared(), id);
    chip.connect(INT_PIN, irq.clone()).unwrap();
    chip.announce(INT_PIN);
    assert_eq!(irq.level(), Level::High);
    pad.sink.set_level(id, pad.line, Level::High);
    assert_eq!(read::<4>(&bus, 0x88), [0x40, 8, 0, 0]);
    assert!(!chip.interrupting());
    write(&bus, 0x80, &[0xff; 4]);
    assert_eq!(read::<4>(&bus, 0x80), [0xef, 0x1f, 0x77, 0]);
    assert_eq!(irq.level(), Level::Low);
    write(&bus, 0x84, &[0x40]);
    assert_eq!(irq.level(), Level::Low, "rectifier-ready still latched");
    write(&bus, 0x85, &[8]);
    assert_eq!(irq.level(), Level::High);
    assert_eq!(read::<2>(&bus, 0x8c), [0x40, 8], "status remains live");
    pad.sink.set_level(id, pad.line, Level::High);
    assert_eq!(irq.level(), Level::High, "same level is not a new event");
    pad.sink.set_level(id, pad.line, Level::Low);
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(read::<2>(&bus, 0x88), [0x80, 0]);
    write(&bus, 0x84, &[0x80]);
    assert_eq!(irq.level(), Level::High);
}

fn snapshot(chip: &Stwlc32) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("qi", CLASS.name).unwrap();
    let mut writer = StateWriter::new(shape);
    chip.save(&mut writer.chunk("qi", CLASS.name, CLASS.version).unwrap())
        .unwrap();
    writer.to_vec().unwrap()
}

#[test]
fn snapshot_resumes_between_the_address_bytes_with_an_interrupt_pending() {
    let (chip, bus) = receiver(Props::new());
    chip.set_pad_present(true);
    write(&bus, 0x80, &[0xc0]);
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Ack);
    bus.write(0);
    let bytes = snapshot(&chip);
    let (other, restored) = receiver(Props::new());
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("qi", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    restored.restore_transaction(bus.transaction().unwrap());
    assert_eq!(snapshot(&other), bytes);
    assert!(other.interrupting());
    restored.write(0x90);
    restored.write(2);
    restored.stop();
    assert_eq!(read::<2>(&restored, 0x8c), [0x80, 8]);
    other.reset(ResetKind::Warm);
    assert!(other.interrupting());
    other.reset(ResetKind::Cold);
    assert!(!other.interrupting());
    assert_eq!(read::<2>(&restored, 0x8c), [0x40, 8]);
}

#[test]
fn properties_are_checked() {
    assert!(Stwlc32::new(&Props::new()).is_err());
    for (key, value) in [("address", 128u64), ("vout-mv", 65536), ("unknown", 0)] {
        let props = Props::new().with("bus", "i2c2").with(key, value);
        assert!(Stwlc32::new(&props).is_err());
    }
}
