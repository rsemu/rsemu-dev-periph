use super::*;
use alloc::vec::Vec;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn gauge(props: Props) -> Bq27520 {
    Bq27520::new(&props.with("bus", "battery")).unwrap()
}

fn write(d: &Bq27520, reg: u8, bytes: &[u8]) {
    let t = &d.target;
    assert_eq!(
        t.address(Address::Seven(t.address), Direction::Write),
        Ack::Ack
    );
    assert_eq!(t.write(reg), Ack::Ack);
    for &byte in bytes {
        assert_eq!(t.write(byte), Ack::Ack);
    }
    t.stop();
}

fn read<const N: usize>(d: &Bq27520, reg: u8) -> [u8; N] {
    let t = &d.target;
    write(d, reg, &[]);
    assert_eq!(
        t.address(Address::Seven(t.address), Direction::Read),
        Ack::Ack
    );
    let mut result = [0; N];
    for (i, dest) in result.iter_mut().enumerate() {
        *dest = t.read();
        assert_eq!(t.peek(), *dest);
        t.read_ack(if i + 1 == N { Ack::Nack } else { Ack::Ack });
    }
    t.stop();
    result
}

fn word(d: &Bq27520, reg: u8) -> u16 {
    u16::from_le_bytes(read(d, reg))
}

fn command(d: &Bq27520, code: u16) -> u16 {
    write(d, 0, &code.to_le_bytes());
    word(d, 0)
}

#[test]
fn control_words_are_little_endian_and_status_tracks_mode_bits() {
    let d = gauge(Props::new().with("address", 0x56u64));
    assert_eq!(
        d.target
            .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write),
        Ack::Nack
    );
    assert_eq!(command(&d, 1), 0x0520);
    assert_eq!(command(&d, 2), 0x0329);
    assert_eq!(command(&d, 0), 0x0083);
    command(&d, 0x11);
    command(&d, 0x13);
    assert_eq!(command(&d, 0), 0x00e3);
    command(&d, 0x12);
    assert_eq!(command(&d, 0), 0x00a3);
    command(&d, 0x14);
    assert_eq!(command(&d, 0), 0x0083);
}

#[test]
fn all_the_standard_commands_describe_the_same_cell() {
    let d = gauge(
        Props::new()
            .with("voltage", 3810u64)
            .with("charge", 60u64)
            .with("capacity", 1200u64)
            .with("current", -180i64)
            .with("temperature", 20i64)
            .with("cycles", 123u64),
    );
    write(&d, 2, &(-360i16).to_le_bytes());
    let main = read::<48>(&d, 0);
    for (reg, expected) in [
        (0x02, -360i16 as u16),
        (0x04, 120),
        (0x06, 2932),
        (0x08, 3810),
        (0x0a, 0x0129),
        (0x0c, 720),
        (0x0e, 1200),
        (0x10, 720),
        (0x12, 1200),
        (0x14, -180i16 as u16),
        (0x16, 240),
        (0x18, -10i16 as u16),
        (0x1a, 4320),
        (0x1c, 0x0264),
        (0x1e, 123),
        (0x20, 60),
        (0x22, -180i16 as u16),
        (0x28, 2932),
        (0x2a, 0),
        (0x2c, 0x0973),
        (0x2e, 1200),
    ] {
        assert_eq!(
            u16::from_le_bytes([main[reg], main[reg + 1]]),
            expected,
            "register {reg:#x}"
        );
    }
    assert_eq!(
        read::<10>(&d, 0x6c),
        [0xd0, 2, 0xd0, 2, 0xb0, 4, 0xb0, 4, 60, 0]
    );
    // The default temperature sensor and all measured values are read-only.
    write(&d, 6, &[0; 42]);
    assert_eq!(read::<48>(&d, 0), main);
    assert!(!d.is_lazy());
    assert_eq!(d.next_event_tick(), None);
}

#[test]
fn full_empty_and_relaxed_cells_use_their_own_flags_and_time_estimates() {
    let full = gauge(Props::new().with("charge", 100u64).with("current", 50i64));
    assert_eq!(word(&full, 0x0a), 0x0228);
    assert_eq!(word(&full, 0x16), u16::MAX);
    assert_eq!(word(&full, 4), u16::MAX);
    let empty = gauge(
        Props::new()
            .with("voltage", 3100u64)
            .with("charge", 0u64)
            .with("current", -32768i64)
            .with("temperature", -10i64),
    );
    assert_eq!(word(&empty, 0x0a), 0x082f);
    assert_eq!(word(&empty, 0x06), 2632);
    assert_eq!(word(&empty, 0x16), 0);
    let resting = gauge(Props::new());
    assert_eq!(word(&resting, 0x16), u16::MAX);
    assert_eq!(word(&resting, 0x20), 75);
    write(&resting, 2, &[1, 0]);
    assert_eq!(word(&resting, 4), u16::MAX);
}

#[test]
fn low_battery_has_hysteresis_and_full_charge_stops_integration() {
    let d = gauge(
        Props::new()
            .with("charge", 15u64)
            .with("current", 3600i64)
            .with("clock-hz", 1000u64),
    );
    assert_ne!(word(&d, 0x0a) & 4, 0);
    d.advance_to(25_000);
    assert_eq!(word(&d, 0x10), 175);
    assert_ne!(word(&d, 0x0a) & 4, 0);
    d.advance_to(26_000);
    assert_eq!(word(&d, 0x0a) & 4, 0);
    d.advance_to(1_000_000);
    assert_eq!(word(&d, 0x20), 100);
    assert_eq!(word(&d, 0x10), 1000);
    assert_eq!(d.next_event_tick(), None);
}

#[test]
fn data_flash_blocks_commit_by_checksum_and_survive_a_power_cycle() {
    let d = gauge(Props::new());
    write(&d, 0x61, &[0]);
    write(&d, 0x3e, &[48, 0]);
    assert_eq!(read::<2>(&d, 0x4a), 1000u16.to_be_bytes());
    write(&d, 0x3e, &[64, 0]);
    assert_eq!(read::<2>(&d, 0x40), OP_CONFIG.to_be_bytes());
    write(&d, 0x3f, &[1]);
    write(&d, 0x40, &[1, 2, 3]);
    assert_eq!(read::<1>(&d, 0x60), [249]);
    write(&d, 0x60, &[249]);
    write(&d, 0x3e, &[48, 1]);
    assert_eq!(read::<3>(&d, 0x40), [0, 0, 0]);
    write(&d, 0x3e, &[64, 1]);
    assert_eq!(read::<3>(&d, 0x40), [1, 2, 3]);
    write(&d, 0x40, &[7]);
    write(&d, 0x60, &[0]); // Bad checksum.
    d.reset(ResetKind::Cold);
    write(&d, 0x3e, &[64, 1]);
    assert_eq!(read::<3>(&d, 0x40), [1, 2, 3]);
}

fn snapshot(d: &Bq27520) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("gauge", CLASS_NAME).unwrap();
    let mut writer = StateWriter::new(shape);
    d.save(&mut writer.chunk("gauge", CLASS_NAME, STATE_VERSION).unwrap())
        .unwrap();
    writer.to_vec().unwrap()
}

#[test]
fn a_snapshot_saves_the_command_latch_and_the_uncommitted_block() {
    let d = gauge(Props::new());
    write(&d, 0x3e, &[48, 2, 1, 2, 3]);
    d.target
        .address(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    d.target.write(0);
    d.target.write(2);
    let bytes = snapshot(&d);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gauge", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    let restored = gauge(Props::new());
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(snapshot(&restored), bytes);
    restored.target.write(0);
    restored.target.stop();
    assert_eq!(word(&restored, 0), 0x0329);
    assert_eq!(read::<5>(&restored, 0x3e), [48, 2, 1, 2, 3]);
}

#[test]
fn malformed_cell_properties_are_rejected() {
    assert!(Bq27520::new(&Props::new()).is_err());
    for (name, value) in [
        ("address", 128u64),
        ("charge", 101),
        ("capacity", 0),
        ("clock-hz", 50),
        ("voltage", 6001),
    ] {
        assert!(Bq27520::new(&Props::new().with("bus", "g").with(name, value)).is_err());
    }
}
