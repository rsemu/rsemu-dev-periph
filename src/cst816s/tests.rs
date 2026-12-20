use super::*;
use alloc::vec::Vec;
use rsemu_core::hosts::HostObjects;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};
use rsemu_core::wire::Wire;

const ADDR: Address = Address::Seven(0x15);

fn setup(props: Props) -> (Cst816s, I2cBus, WireSource) {
    let d = Cst816s::new(&props.with("clock-hz", 1000u64)).unwrap();
    let bus = I2cBus::new();
    bus.attach(d.slave()).unwrap();
    let id = WireId(1);
    let pin = WireSource::new(Wire::builder().source(id).build_shared(), id);
    d.connect(IRQ_PIN, pin.clone()).unwrap();
    d.announce(IRQ_PIN);
    (d, bus, pin)
}

fn write(bus: &I2cBus, reg: u8, value: u8) {
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Ack);
    assert_eq!(bus.write(reg), Ack::Ack);
    assert_eq!(bus.write(value), Ack::Ack);
    bus.stop();
}

fn read<const N: usize>(bus: &I2cBus, reg: u8) -> [u8; N] {
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Ack);
    assert_eq!(bus.write(reg), Ack::Ack);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Ack);
    let values =
        ::core::array::from_fn(|i| bus.read(if i + 1 == N { Ack::Nack } else { Ack::Ack }));
    bus.stop();
    values
}

#[test]
fn product_and_version_registers_are_read_only() {
    for (variant, id) in [("cst816s", 0xb4), ("cst816t", 0xb5), ("cst816d", 0xb6)] {
        let (_, bus, _) = setup(
            Props::new()
                .with("variant", variant)
                .with("version", 0x32u64),
        );
        assert_eq!(bus.start(Address::Seven(0x14), Direction::Read), Ack::Nack);
        write(&bus, 0xa7, 0);
        assert_eq!(read::<3>(&bus, 0xa7), [id, 0, 0x32]);
        assert_eq!(read::<1>(&bus, 0x15), [0x32]);
    }
}

#[test]
fn embed_fire_reads_a_contact_after_each_falling_edge_then_a_lift() {
    // The board from rsemu/rsemu#297. The software reads 01..06 as a
    // single transaction and accepts event 10b only.
    let (d, bus, irq) = setup(Props::new().with("mirror-x", true));
    d.panel().press(14, 289);
    d.advance_to(9);
    assert_eq!(irq.level(), Level::High);
    d.advance_to(10);
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(read::<6>(&bus, 1), [0, 1, 0x80, 225, 1, 33]);
    d.advance_to(11);
    assert_eq!(irq.level(), Level::High);
    d.panel().press(100, 290);
    d.advance_to(20);
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(read::<6>(&bus, 1), [0, 1, 0x80, 139, 1, 34]);
    d.panel().release();
    d.advance_to(30);
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(read::<6>(&bus, 1), [3, 0, 0x40, 139, 1, 34]);
    d.advance_to(31);
    assert_eq!(irq.level(), Level::High);
    assert_eq!(d.next_event_tick(), Some(2030));
}

#[test]
fn idle_address_nacks_end_on_touch_or_reset_and_can_be_disabled() {
    let (d, bus, _) = setup(Props::new());
    assert_eq!(d.next_event_tick(), Some(2000));
    d.advance_to(1999);
    assert_eq!(read::<1>(&bus, 0xfe), [0]);
    d.advance_to(2000);
    assert_eq!(bus.start(ADDR, Direction::Write), Ack::Nack);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Nack);
    d.panel().press(20, 30);
    d.panel().release();
    assert_eq!(read::<1>(&bus, 0xa7), [0xb4]);
    d.advance_to(2010);
    assert_eq!(read::<6>(&bus, 1), [0, 1, 0x80, 20, 0, 30]);
    d.advance_to(2020);
    assert_eq!(read::<6>(&bus, 1), [5, 0, 0x40, 20, 0, 30]);
    d.advance_to(4020);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Nack);
    d.reset(ResetKind::Cold);
    write(&bus, 0xfe, 1);
    d.advance_to(10_000);
    assert_eq!(read::<1>(&bus, 0xfe), [1]);
    write(&bus, 0xf9, 1);
    write(&bus, 0xfe, 0);
    d.advance_to(11_000);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Nack);
    let reset = d.sink(RESET_PIN, &[WireId(2)]).unwrap();
    reset.sink.set_level(WireId(2), 0, Level::Low);
    assert_eq!(bus.start(ADDR, Direction::Read), Ack::Nack);
    reset.sink.set_level(WireId(2), 0, Level::High);
    assert_eq!(read::<1>(&bus, 0xf9), [2]);
}

fn save(d: &Cst816s) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tp", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    d.save(&mut wr.chunk("tp", CLASS_NAME, CLASS.version).unwrap())
        .unwrap();
    wr.to_vec().unwrap()
}

#[test]
fn a_recorded_tap_and_an_in_progress_irq_round_trip() {
    let hosts = Arc::new(HostObjects::new());
    let panel = touch::open(&hosts, "screen").unwrap();
    let (d, _, irq) = setup(Props::new().with("touch", "screen").with_hosts(hosts));
    let sink = touch::sink(&panel);
    sink.deliver(&touch::movement(1, true, 9, 9));
    assert_eq!(d.next_event_tick(), Some(2000));
    sink.deliver(&touch::movement(0, true, 7, 15));
    d.advance_to(10);
    assert_eq!(irq.level(), Level::Low);
    assert_eq!(d.panel().register(4), 7);
    let bytes = save(&d);
    let (back, _, pin) = setup(Props::new());
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tp", CLASS_NAME, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&back), bytes);
    assert_eq!(pin.level(), Level::Low);
    for dev in [&d, &back] {
        dev.advance_to(11);
        dev.panel().release();
        dev.advance_to(20);
    }
    assert_eq!(save(&d), save(&back));
    assert_eq!(d.panel().register(1), 5);
}
