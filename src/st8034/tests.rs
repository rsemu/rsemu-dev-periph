use super::*;
use alloc::vec::Vec;
use rsemu_bus::uart::LINK_CAPACITY;
use rsemu_core::hosts::HostObjects;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};
use rsemu_core::wire::{Pull, Wire};

fn fixture(props: Props) -> (St8034, Arc<LinkEnd>, Arc<LinkEnd>) {
    let hosts = Arc::new(HostObjects::new());
    let mcu = links::open(&hosts, "serial").unwrap().end(Side::A);
    let card = links::open(&hosts, "slot").unwrap().end(Side::B);
    let d = St8034::new(
        &props
            .with("link", "serial")
            .with("card", "slot")
            .with_hosts(hosts),
    )
    .unwrap();
    (d, mcu, card)
}

fn input(d: &St8034, name: &str, high: bool) {
    let id = WireId(19);
    let pin = d.sink(name, &[id]).unwrap();
    pin.sink.set_level(id, pin.line, Level::from_bool(high));
}

fn pin(d: &St8034, name: &str) -> WireSource {
    let id = WireId(1);
    let pin = WireSource::new(
        Wire::builder().source(id).resolved(Pull::Up).build_shared(),
        id,
    );
    d.connect(name, pin.clone()).unwrap();
    d.announce(name);
    pin
}

fn start(d: &St8034) {
    input(d, "cmdvccn", false);
    d.advance_to(3000);
    input(d, "rstin", true);
}

fn save(d: &St8034) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("slot", CLASS_NAME).unwrap();
    let mut writer = StateWriter::new(shape);
    d.save(&mut writer.chunk("slot", CLASS_NAME, CLASS.version).unwrap())
        .unwrap();
    writer.to_vec().unwrap()
}

fn load(d: &St8034, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("slot", CLASS_NAME, CLASS.version, &Migrations::new())
        .unwrap();
    d.load(&mut chunk.reader()).unwrap();
    // A device loaded later can transiently announce its own reset state.
    input(d, "cmdvccn", true);
    input(d, "rstin", false);
    d.after_load();
}

#[test]
fn contacts_activate_and_deactivate_in_order() {
    let (d, _, _) = fixture(Props::new());
    let vcc = pin(&d, "vcc");
    let io = pin(&d, "io-enable");
    let clk = pin(&d, "clk");
    let rst = pin(&d, "rst");
    let outputs = || [vcc.level(), io.level(), clk.level(), rst.level()].map(Level::is_high);
    input(&d, "rstin", true);
    input(&d, "cmdvccn", false);
    d.advance_to(2559);
    assert_eq!(outputs(), [false; 4]);
    d.advance_to(2560);
    assert_eq!(outputs(), [true, false, false, false]);
    d.advance_to(2762);
    assert_eq!(outputs(), [true, true, false, false]);
    d.advance_to(2798);
    input(&d, "clkin", true);
    assert_eq!(outputs(), [true, true, true, false]);
    d.advance_to(2833);
    assert_eq!(outputs(), [true; 4]);

    input(&d, "cmdvccn", true);
    d.advance_to(2835);
    assert_eq!(outputs(), [true, true, true, false]);
    d.advance_to(2846);
    assert_eq!(outputs(), [true, true, false, false]);
    d.advance_to(2858);
    assert_eq!(outputs(), [true, false, false, false]);
    d.advance_to(2870);
    assert_eq!(outputs(), [false; 4]);
    assert_eq!(d.next_event_tick(), None);
}

#[test]
fn switch_bounce_is_filtered_but_removal_and_fault_stop_the_session() {
    let (d, mcu, card) = fixture(Props::new().with("present", false));
    let off = pin(&d, "offn");
    assert!(off.net_level().is_low());
    input(&d, "presn", false);
    d.advance_to(2500);
    input(&d, "presn", true);
    d.advance_to(3000);
    input(&d, "pres", true);
    d.advance_to(7266);
    assert!(off.net_level().is_low());
    d.advance_to(7267);
    assert_eq!(off.drive_state(), Drive::HiZ);
    assert!(off.net_level().is_high());
    input(&d, "rstin", true);
    input(&d, "cmdvccn", false);
    d.advance_to(11000);
    assert_eq!(d.card_mv(), 3000);
    input(&d, "pres", false);
    assert!(off.net_level().is_low());
    assert_eq!(mcu.write(&[1]), 1);
    d.advance_to(11040);
    assert_eq!(card.pending(), 0);
    assert_eq!(d.card_mv(), 0);
    input(&d, "cmdvccn", true);
    input(&d, "pres", true);
    d.advance_to(16000);
    input(&d, "cmdvccn", false);
    d.advance_to(19000);
    input(&d, "fault", true);
    input(&d, "fault", false);
    d.advance_to(20000);
    assert!(off.net_level().is_low());
    assert_eq!(d.card_mv(), 0);
    input(&d, "cmdvccn", true);
    assert!(off.net_level().is_high());
}

#[test]
fn voltage_straps_and_at_selection_pulse() {
    let (hn, _, _) = fixture(Props::new());
    input(&hn, "vcc-sel", true);
    start(&hn);
    assert_eq!(hn.card_mv(), 5000);
    input(&hn, "vcc-sel2", false);
    assert_eq!(hn.card_mv(), 3000);
    input(&hn, "vcc-sel1", false);
    assert_eq!(hn.card_mv(), 1800);

    let (at, _, _) = fixture(Props::new().with("variant", "st8034at"));
    at.advance_to(31000);
    input(&at, "cmdvccn", false);
    at.advance_to(34000);
    assert_eq!(at.card_mv(), 5000);
    input(&at, "cmdvccn", true);
    at.advance_to(35000);
    input(&at, "cmdvccn", false);
    at.advance_to(38000);
    assert_eq!(at.card_mv(), 3000);
}

#[test]
fn divider_table_and_synchronous_switch_on_a_whole_period() {
    for (at, a, b, divisor) in [
        (false, false, false, 8),
        (false, false, true, 4),
        (false, true, true, 2),
        (false, true, false, 1),
        (true, true, false, 2),
        (true, false, false, 1),
    ] {
        let variant = if at { "st8034at" } else { "st8034hn" };
        let (d, _, _) = fixture(Props::new().with("variant", variant));
        let clk = pin(&d, "clk");
        input(&d, if at { "clkdiv" } else { "clkdiv1" }, a);
        input(&d, "clkdiv2", b);
        start(&d);
        for edge in 0..2 * divisor {
            input(&d, "clkin", edge % 2 == 0);
            assert_eq!(clk.level().is_high(), edge < divisor);
            if edge == 0 {
                input(&d, "clkdiv1", !at);
                input(&d, "clkdiv2", false);
            }
        }
        input(&d, "clkin", true);
        assert!(clk.level().is_high());
        input(&d, "clkin", false);
        assert!(clk.level().is_low());
    }
}

#[test]
fn resolved_aux_paths_do_not_feed_their_own_pulldowns_back() {
    let (d, _, _) = fixture(Props::new());
    let connect = |name| {
        let id = WireId(5);
        let peer = WireId(6);
        let p = d.sink(name, &[id, peer]).unwrap();
        let net = Wire::builder()
            .source(id)
            .source(peer)
            .resolved(Pull::Up)
            .sink(p.sink, p.line)
            .build_shared();
        d.connect(name, WireSource::new(net.clone(), id)).unwrap();
        let end = WireSource::new(net, peer);
        end.release();
        d.announce(name);
        end
    };
    let host = connect("aux1uc");
    let slot = connect("aux1");
    assert!(host.net_level().is_high());
    assert!(slot.net_level().is_low());
    // The card was already holding AUX low while the interface clamped it.
    slot.lower();
    start(&d);
    assert!(host.net_level().is_low());
    slot.release();
    assert!(host.net_level().is_high());
    assert!(slot.net_level().is_high());
    host.lower();
    assert!(slot.net_level().is_low());
    // The direction can reverse without a high interval.
    slot.lower();
    host.release();
    assert!(host.net_level().is_low());
    slot.release();
    assert!(host.net_level().is_high());
    assert!(slot.net_level().is_high());
    slot.lower();
    assert!(host.net_level().is_low());
    slot.release();
    assert!(host.net_level().is_high());
}

struct Answer(Arc<LinkEnd>);
impl WireSink for Answer {
    fn set_level(&self, _: WireId, _: u32, level: Level) {
        if level.is_high() {
            self.0.write(&[0x3b, 0x00]);
        }
    }
}

#[test]
fn reset_gates_both_directions_and_allows_a_card_to_answer_immediately() {
    let (d, mcu, card) = fixture(Props::new());
    let id = WireId(1);
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::new(Answer(card.clone())), 0)
        .build_shared();
    d.connect("rst", WireSource::new(wire, id)).unwrap();
    mcu.write(&[0x11]);
    card.write(&[0x22]);
    start(&d);
    d.advance_to(3002);
    let mut rx = [0; 2];
    assert_eq!(mcu.read(&mut rx), 2);
    assert_eq!(rx, [0x3b, 0x00]);
    assert_eq!(card.pending(), 0);
    mcu.write(&[0x12, 0x34]);
    d.advance_to(3004);
    assert_eq!(card.read(&mut rx), 2);
    assert_eq!(rx, [0x12, 0x34]);
    assert_eq!(mcu.pending(), 0);
    input(&d, "rstin", false);
    card.write(&[0xff]);
    input(&d, "rstin", true);
    d.advance_to(3010);
    assert_eq!(mcu.read(&mut rx), 2);
    assert_eq!(rx, [0x3b, 0x00]);
}

#[test]
fn a_full_peer_retries_the_same_character_across_restore() {
    let (d, mcu, card) = fixture(Props::new());
    start(&d);
    assert_eq!(mcu.write(&[1; LINK_CAPACITY]), LINK_CAPACITY);
    d.advance_to(3000 + LINK_CAPACITY as u64);
    assert_eq!(card.pending(), LINK_CAPACITY);
    mcu.write(&[0x21, 0x22]);
    d.advance_to(3001 + LINK_CAPACITY as u64);
    let bytes = save(&d);
    let (back, _, restored) = fixture(Props::new());
    load(&back, &bytes);
    assert_eq!(save(&back), bytes);
    let mut buf = [0; LINK_CAPACITY];
    assert_eq!(card.read(&mut buf), LINK_CAPACITY);
    for (dev, end) in [(&d, card), (&back, restored)] {
        dev.advance_to(3010 + LINK_CAPACITY as u64);
        assert_eq!(end.read(&mut buf), 2);
        assert_eq!(&buf[..2], &[0x21, 0x22]);
    }
    assert_eq!(save(&d), save(&back));
}
