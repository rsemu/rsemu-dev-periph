//! A clocked ST8034 with named UART peers and a divided card clock.
#![cfg(feature = "dev-st8034")]

mod common;

use rsemu_bus::uart::{LinkEnd, Side, links};
use rsemu_core::clock::GlobalTime;
use rsemu_core::device::ResetKind;
use rsemu_core::host::chardev::CharDevice;
use rsemu_core::machine::{Machine, build};
use std::sync::Arc;

const BOARD: &str = r#"
machine "slot" {
  osc tick = 1000000 Hz
  object slot "st.st8034" {
    clock = tick, clock-hz = 1000000, clkin-hz = 250000
    link = "serial", card = "contact"
  }
  object reset "wire.level-to-edge" { edge = "rising" }
  object clocked "wire.level-to-edge" { edge = "rising" }
  object status "wire.level-to-edge" { edge = "falling" }
  wire gnd -> slot.cmdvccn
  wire vcc -> slot.rstin
  wire vcc -> slot.clkdiv1
  wire vcc -> slot.clkdiv2
  wire slot.rst -> reset.in
  wire slot.clk -> clocked.in
  wire slot.offn -> status.in { pull = "up" }
}
"#;

struct Board {
    machine: Machine,
    usart: Arc<LinkEnd>,
    card: Arc<LinkEnd>,
}

impl Board {
    fn new() -> Self {
        let c = common::catalog();
        let opts = c.build_options();
        let hosts = &opts.realize.hosts;
        let usart = links::open(hosts, "serial").unwrap().end(Side::A);
        let card = links::open(hosts, "contact").unwrap().end(Side::B);
        let mut machine = build("slot.machine", BOARD, c.registry(), &opts).unwrap();
        machine.reset(ResetKind::Cold);
        machine.sweep();
        Self {
            machine,
            usart,
            card,
        }
    }

    fn advance(&mut self, us: u64) {
        // Sample just inside each microsecond tick, away from fixed-point rounding.
        self.machine
            .run_for(GlobalTime::from_nanos(us * 1000 + 10))
            .unwrap();
    }

    fn high(&self, pin: &str) -> bool {
        self.machine
            .nets()
            .iter()
            .find(|net| net.sources().iter().any(|src| src.port == pin))
            .unwrap()
            .wire()
            .resolve_net()
            .is_high()
    }
}

#[test]
fn a_mid_activation_snapshot_preserves_the_reset_deadline_and_clock_phase() {
    let mut first = Board::new();
    assert!(first.high("offn"));
    first.advance(2802);
    assert!(!first.high("rst"));
    assert!(first.high("clk"));
    let bytes = first.machine.save().unwrap();
    let mut back = Board::new();
    back.machine.load(&bytes).unwrap();
    for b in [&mut first, &mut back] {
        b.advance(2);
        assert!(!b.high("clk"));
        b.advance(4);
        assert!(b.high("clk"));
        b.advance(24);
        assert!(!b.high("rst"));
        b.advance(1);
        assert!(b.high("rst"));
    }
    assert_eq!(
        first.machine.state_hash().unwrap(),
        back.machine.state_hash().unwrap()
    );
}

#[test]
fn both_inbound_queues_and_their_delivery_order_survive_restore() {
    let mut first = Board::new();
    first.advance(3000);
    assert!(first.high("rst"));
    first.usart.write(&[0x45, 0x67]);
    first.card.write(&[0x89, 0xab]);
    let bytes = first.machine.save().unwrap();
    let mut back = Board::new();
    back.machine.load(&bytes).unwrap();
    for b in [&mut first, &mut back] {
        b.advance(1);
        assert_eq!((b.card.pending(), b.usart.pending()), (1, 0));
        b.advance(3);
        let mut data = [0; 2];
        assert_eq!(b.card.read(&mut data), 2);
        assert_eq!(data, [0x45, 0x67]);
        assert_eq!(b.usart.read(&mut data), 2);
        assert_eq!(data, [0x89, 0xab]);
    }
    assert_eq!(
        first.machine.state_hash().unwrap(),
        back.machine.state_hash().unwrap()
    );
}
