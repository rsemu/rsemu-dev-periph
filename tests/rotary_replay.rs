//! Detents, push and replay observed at a board's pull-ups.
#![cfg(feature = "dev-rotary-encoder")]

mod common;

use std::sync::Arc;

use rsemu_core::clock::GlobalTime;
use rsemu_core::device::ResetKind;
use rsemu_core::hosts::HostObjects;
use rsemu_core::machine::{BuildOptions, Machine};
use rsemu_core::record::{InputLog, Recorder};
use rsemu_dev_periph::rotary::{Movement, ports};

const BOARD: &str = r#"
machine "wheel" {
  osc clk = 1000000 Hz
  space mem { width = 16, unassigned = read-as-ones }
  object wram "ram" { size = 1K }
  map mem 0x0000 size 1K = wram
  object wheel "rotary.encoder" { clock = clk, edge-ticks = 2000, port = "knob" }
  object first  "wire.level-to-edge" { edge = "both" }
  object second "wire.level-to-edge" { edge = "both" }
  object button "wire.level-to-edge" { edge = "both" }
  wire wheel.a    -> first.in  { pull = "up" }
  wire wheel.b    -> second.in { pull = "up" }
  wire wheel.push -> button.in { pull = "up" }
}
"#;

fn board(recorder: &Arc<Recorder>) -> Machine {
    let hosts = Arc::new(HostObjects::new());
    let dial = ports::open(&hosts, "knob").unwrap();
    recorder
        .register(ports::channel("knob"), ports::sink(&dial))
        .unwrap();
    let catalog = common::catalog();
    let mut options = BuildOptions::new()
        .with_classes(catalog.classes().clone())
        .with_bindings(catalog.bindings().clone());
    options.realize.hosts = hosts;
    let mut m =
        rsemu_core::machine::build("wheel.machine", BOARD, catalog.registry(), &options).unwrap();
    m.set_recorder(Arc::clone(recorder)).unwrap();
    m.reset(ResetKind::Cold);
    m.sweep();
    m
}

fn closed(machine: &Machine) -> [bool; 3] {
    ["a", "b", "push"].map(|port| {
        let net = machine
            .nets()
            .iter()
            .find(|n| n.sources().iter().any(|src| src.port == port))
            .unwrap();
        net.wire().resolve_net().is_low()
    })
}

fn start(recorder: &Recorder) {
    recorder
        .post(
            &ports::channel("knob"),
            &[
                Movement::Forward as u8,
                Movement::Press as u8,
                Movement::Backward as u8,
            ],
        )
        .unwrap();
}

// Cross each millisecond boundary by a nanosecond. Fixed-point time
// otherwise rounds the observation down to the preceding clock tick.
const MS: GlobalTime = GlobalTime::from_nanos(1_000_001);

#[test]
fn two_opposite_detents_with_the_button_held_replay_at_the_same_ticks() {
    let record = Arc::new(Recorder::recording());
    let mut m = board(&record);
    assert_eq!(closed(&m), [false; 3]);
    m.run_for(MS).unwrap();
    start(&record);
    let mut seen = Vec::new();
    for (a, b) in [
        (true, false),
        (true, true),
        (false, true),
        (false, false),
        (false, true),
        (true, true),
        (true, false),
        (false, false),
    ] {
        let before = closed(&m);
        m.run_for(MS).unwrap();
        assert_eq!(closed(&m), [before[0], before[1], true]);
        m.run_for(MS).unwrap();
        assert_eq!(closed(&m), [a, b, true]);
        seen.push(m.state_hash().unwrap());
    }
    record
        .post(&ports::channel("knob"), &[Movement::Release as u8])
        .unwrap();
    m.run_for(MS).unwrap();
    assert_eq!(closed(&m), [false; 3]);
    let log = InputLog::decode(&record.log().encode().unwrap()).unwrap();
    let replay = Arc::new(Recorder::replaying(log));
    let mut back = board(&replay);
    back.run_for(MS).unwrap();
    for hash in seen {
        back.run_for(MS).unwrap();
        back.run_for(MS).unwrap();
        assert_eq!(back.state_hash().unwrap(), hash);
    }
    back.run_for(MS).unwrap();
    assert_eq!(back.state_hash().unwrap(), m.state_hash().unwrap());
    assert_eq!(replay.cursor(), 2);
}

#[test]
fn resume_mid_detent_with_another_turn_waiting() {
    let record = Arc::new(Recorder::recording());
    let mut m = board(&record);
    start(&record);
    for _ in 0..3 {
        m.run_for(MS).unwrap();
    }
    assert_eq!(closed(&m), [true, false, true]);
    let snapshot = m.save().unwrap();
    let mut back = board(&Arc::new(Recorder::recording()));
    back.load(&snapshot).unwrap();
    assert_eq!(back.save().unwrap(), snapshot);
    for _ in 0..14 {
        m.run_for(MS).unwrap();
        back.run_for(MS).unwrap();
        assert_eq!(closed(&back), closed(&m));
        assert_eq!(back.state_hash().unwrap(), m.state_hash().unwrap());
    }
    assert_eq!(closed(&back), [false, false, true]);
}
