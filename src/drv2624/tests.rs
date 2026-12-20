use super::*;
use alloc::vec::Vec;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};

const ADDR: Address = Address::Seven(DEFAULT_ADDRESS);

fn dev() -> Drv2624 {
    Drv2624::with_bus(None, DEFAULT_ADDRESS)
}

fn write(d: &Drv2624, reg: u8, data: &[u8]) {
    let t = &d.target;
    assert_eq!(t.address(ADDR, Direction::Write), Ack::Ack);
    t.write(reg);
    for b in data {
        assert_eq!(t.write(*b), Ack::Ack);
    }
    t.stop();
}

/// `n` bytes from wherever the pointer is.
fn read_on(d: &Drv2624, n: usize) -> Vec<u8> {
    let t = &d.target;
    assert_eq!(t.address(ADDR, Direction::Read), Ack::Ack);
    let out = (0..n)
        .map(|i| {
            let b = t.read();
            t.read_ack(if i + 1 == n { Ack::Nack } else { Ack::Ack });
            b
        })
        .collect();
    t.stop();
    out
}

fn read(d: &Drv2624, reg: u8, n: usize) -> Vec<u8> {
    let t = &d.target;
    t.address(ADDR, Direction::Write);
    t.write(reg);
    read_on(d, n)
}

fn save(d: &Drv2624) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("haptic", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("haptic", CLASS.name, CLASS.version).unwrap();
        d.save(&mut chunk).unwrap();
    }
    wr.to_vec().unwrap()
}

fn pin(d: &Drv2624, name: &str) -> WireSource {
    use rsemu_core::wire::{Wire, WireId};
    let id = WireId(1);
    let source = WireSource::new(Wire::builder().source(id).build_shared(), id);
    d.connect(name, source.clone()).unwrap();
    d.announce(name);
    source
}

#[test]
fn safe7_setup_and_individual_ram_writes() {
    let d = dev();
    assert_eq!(
        d.slave().address(Address::Seven(0x59), Direction::Read),
        Ack::Nack
    );
    assert_eq!(read(&d, 0, 1), [0x03]);
    write(&d, 0, &[0xff]);
    assert_eq!(read(&d, 0, 1), [0x03]);
    assert_eq!(
        read(
            &Drv2624::configured(None, DEFAULT_ADDRESS, 1000, 0x13),
            0,
            1
        ),
        [0x13]
    );
    assert_eq!(d.register(0x28), 0x11);
    // Safe 7 firmware 2.13.1, including the RAM prefix in rsemu/rsemu#249.
    for (reg, value) in [(8, 0x88), (0x1f, 0x1b), (0x20, 0x96), (0x23, 0x36)] {
        write(&d, reg, &[value]);
        assert_eq!(d.register(reg), value);
    }
    assert_eq!(read(&d, 0x27, 1), [0x10]);
    write(&d, 0x27, &[0x10]);
    write(&d, 0x28, &[0x11]);
    assert_eq!(read(&d, 0x29, 1), [0x0c]);
    write(&d, 0x29, &[0x0c]);
    write(&d, 0xfd, &[0]);
    write(&d, 0xfe, &[0]);
    let payload = [0, 0, 4, 0x12, 0x2d, 3, 0x3f, 2, 0x37];
    for byte in payload {
        write(&d, 0xff, &[byte]);
    }
    assert_eq!(read(&d, 0xfd, 2), [0, 9]);
    assert_eq!(read(&d, 0x27, 3), [0x10, 0x11, 0x0c]);
    write(&d, 0xfd, &[0, 0]);
    assert_eq!(read(&d, 0xff, payload.len()), payload);
    write(&d, 0xfd, &[3, 0xff, 0x55, 0xaa]);
    write(&d, 0xfd, &[3, 0xff]);
    assert_eq!(read(&d, 0xff, 2), [0x55, 0xaa]);
    d.reset(ResetKind::Warm);
    assert_eq!(d.register(0x1f), 0x1b);
    d.reset(ResetKind::Cold);
    assert_eq!(d.register(0x1f), 0x3f);
    assert_eq!(read(&d, 0xff, 2), [0, 0]);
}

fn start(d: &Drv2624) {
    // Effect 1 starts at 4 and has two voltage-time pairs. Repeat once.
    write(d, 0xfd, &[0, 0, 0, 0, 4, 0x24, 0x3f, 2, 0, 3]);
    write(d, 0x07, &[9]);
    write(d, 2, &[0]);
    write(d, 0x0f, &[1, 0x81, 0]);
    write(d, 0x0c, &[1]);
}

#[test]
fn sequence_completes_in_virtual_time_and_status_clears_only_on_read() {
    let d = dev();
    let vib = pin(&d, VIBRATING_PIN);
    let irq = pin(&d, INT_PIN);
    d.advance_to(45);
    start(&d);
    // (2+3) * 5ms * 2 + a 10ms wait.
    assert_eq!(d.next_event_tick(), Some(60_045));
    d.advance_to(60_044);
    assert_eq!(vib.level(), Level::High);
    assert_eq!(irq.level(), Level::High);
    assert_eq!(read(&d, 12, 1), [1]);
    d.advance_to(60_045);
    assert_eq!(vib.level(), Level::Low);
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(read(&d, 12, 1), [0]);
    write(&d, 1, &[]);
    let before = save(&d);
    assert_eq!(d.slave().peek(), DONE);
    assert_eq!(d.register(1), DONE);
    assert_eq!(save(&d), before);
    assert_eq!(read_on(&d, 1), [DONE]);
    assert_eq!(irq.level(), Level::High);
    assert_eq!(read(&d, 1, 1), [0]);
}

#[test]
fn completion_while_a_status_byte_is_on_the_wire_survives_the_ack() {
    let d = dev();
    let irq = pin(&d, INT_PIN);
    let bus = I2cBus::new();
    bus.attach(d.slave()).unwrap();
    start(&d);
    d.advance_to(59_999);
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Ack);
    assert_eq!(bus.write(1), Ack::Ack);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Ack);
    assert_eq!(bus.read_byte(), 0);
    d.advance_to(60_000);
    assert_eq!(irq.level(), Level::Low);
    bus.read_ack(Ack::Nack);
    bus.stop();
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(read(&d, 1, 1), [DONE]);
    assert_eq!(irq.level(), Level::High);
}

#[test]
fn rtp_stop_mode_change_finite_and_infinite_loops() {
    let d = dev();
    write(&d, 12, &[1]);
    assert!(d.vibrating());
    assert_eq!(d.next_event_tick(), None);
    write(&d, 7, &[1]);
    assert!(!d.vibrating());
    write(&d, 0x0d, &[0x20]);
    write(&d, 0x17, &[1]);
    write(&d, 0x19, &[2]);
    start(&d);
    assert_eq!(d.next_event_tick(), Some(90_000));
    write(&d, 12, &[0]);
    assert!(!d.vibrating());
    write(&d, 0x19, &[7]);
    start(&d);
    assert_eq!(d.next_event_tick(), None);
    d.advance_to(1_000_000);
    assert!(d.vibrating());
    write(&d, 7, &[3]);
    write(&d, 12, &[1]);
    assert!(!d.vibrating());
    d.advance_to(1_010_000);
    assert_eq!(read(&d, 1, 1), [DONE]);
}

#[test]
fn corrupt_ram_header_does_not_index_past_the_end() {
    let d = dev();
    write(&d, 0xfd, &[0, 1, 0xff, 0xff, 2]);
    write(&d, 7, &[1]);
    write(&d, 12, &[1]);
    assert!(!d.vibrating());
    assert_eq!(read(&d, 1, 1), [PROGRAM_ERROR]);
}

#[test]
fn snapshot_resumes_a_ram_burst_and_a_running_effect() {
    let d = dev();
    start(&d);
    d.advance_to(999);
    write(&d, 0xfd, &[0, 4]);
    write(&d, 0xff, &[]);
    let bytes = save(&d);
    let back = dev();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("haptic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&back), bytes);
    for device in [&back, &d] {
        assert!(device.vibrating());
        assert_eq!(device.target.peek(), 0x3f);
        assert_eq!(read_on(device, 2), [0x3f, 2]);
        device.advance_to(60_000);
        assert!(!device.vibrating());
        assert_eq!(device.register(1), DONE);
    }
    assert_eq!(save(&back), save(&d));
}
