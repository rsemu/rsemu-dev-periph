//! A sleeping panel wakes on a recorded finger, including on replay.
#![cfg(feature = "dev-cst816s")]

mod common;

use std::sync::Arc;

use rsemu_core::clock::GlobalTime;
use rsemu_core::device::ResetKind;
use rsemu_core::hosts::HostObjects;
use rsemu_core::machine::{BuildOptions, Machine};
use rsemu_core::record::Recorder;
use rsemu_dev_periph::cst816s::{Panel, touch};

const BOARD: &str = r#"
machine "touch" {
  osc clk = 1000000 Hz
  space mem { width = 16, unassigned = read-as-ones }
  object wram "ram" { size = 1K }
  object tp "hynitron.cst816s" { clock = clk, clock-hz = 1000000, version = 22 }
  object edge "wire.level-to-edge" { edge = "falling" }
  map mem 0x0000 size 1K = wram
  wire tp.irq -> edge.in
}
"#;

fn board(recorder: &Arc<Recorder>) -> (Machine, Arc<Panel>) {
    let hosts = Arc::new(HostObjects::new());
    let panel = touch::open(&hosts, "touch").unwrap();
    recorder
        .register(touch::channel("touch"), touch::sink(&panel))
        .unwrap();
    let c = common::catalog();
    let mut options = BuildOptions::new()
        .with_classes(c.classes().clone())
        .with_bindings(c.bindings().clone());
    options.realize.hosts = hosts;
    let mut m = rsemu_core::machine::build("tp.machine", BOARD, c.registry(), &options).unwrap();
    m.set_recorder(Arc::clone(recorder)).unwrap();
    m.reset(ResetKind::Cold);
    m.sweep();
    m.run_for(GlobalTime::from_nanos(2_100_000_000)).unwrap();
    (m, panel)
}

#[test]
fn a_recorded_touch_wakes_the_panel_and_pulses_the_wire_on_replay() {
    let record = Arc::new(Recorder::recording());
    let (mut first, panel) = board(&record);
    record
        .post(&touch::channel("touch"), &touch::movement(0, true, 100, 85))
        .unwrap();
    let during = GlobalTime::from_nanos(10_500_000);
    first.run_for(during).unwrap();
    assert_eq!(panel.register(0x15), 22);
    assert_eq!(panel.register(4), 100);
    assert!(first.nets()[0].wire().resolve_net().is_low());
    let hash = first.state_hash().unwrap();
    let replay = Arc::new(Recorder::replaying(record.log()));
    let (mut back, _) = board(&replay);
    back.run_for(during).unwrap();
    assert_eq!(back.state_hash().unwrap(), hash);
    back.run_for(GlobalTime::from_nanos(1_000_000)).unwrap();
    assert!(back.nets()[0].wire().resolve_net().is_high());
}
