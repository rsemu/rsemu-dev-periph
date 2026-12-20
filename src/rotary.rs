//! A full-step mechanical rotary encoder and its optional push switch.
//!
//! Like Panasonic's EVQWK (Encoders/EVQWK, "Output Signals" and "Push-on
//! Switch"), two contacts share a common. Here the common is ground. Wire
//! `a`, `b` and optionally `push` to GPIOs with pull-ups. Open contacts
//! release the net. One forward detent closes A, closes B, releases A, then
//! releases B. Swap A and B for the other sense. Holding the button does
//! not interfere with turning. No contact bounce is modelled.
//!
//! `object dial "rotary.encoder" { clock = clk, edge-ticks = 2 }` spaces the
//! four edges by 2 ms on a 1 kHz clock. The first edge follows the same delay.
//! Detents arriving during a turn queue in order. A press or release takes
//! effect on delivery. Post one or more [`Movement`] bytes to
//! [`ports::channel`] on the machine recorder to deliver them deterministically.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::Arc;

use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::sched::{AccessKind, LazyHandle};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Drive, WireSource};

/// The class in a machine description.
pub const CLASS_NAME: &str = "rotary.encoder";
/// The host dial name when no `port` is given.
pub const DEFAULT_PORT: &str = "rotary";
const PINS: [&str; 3] = ["a", "b", "push"];

/// One host action. The discriminant is its byte on the record/replay channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Movement {
    /// One detent with A leading B.
    Forward = 1,
    /// One detent with B leading A.
    Backward = 2,
    /// Close the push switch.
    Press = 3,
    /// Open the push switch.
    Release = 4,
}

#[derive(Debug, Default)]
struct State {
    interval: u64,
    ticks: u64,
    next: u64,
    /// The turn at the front owns the contacts until the next detent.
    turns: VecDeque<bool>,
    phase: u8,
    pressed: bool,
}

impl State {
    fn contacts(&self) -> [bool; 3] {
        // Gray code around the four positions. At a detent both are open.
        let a = matches!(self.phase, 1 | 2);
        let b = matches!(self.phase, 2 | 3);
        [a, b, self.pressed]
    }

    fn step(&mut self) {
        self.ticks = self.next;
        self.phase = (self.phase + if self.turns[0] { 1 } else { 3 }) & 3;
        if self.phase == 0 {
            self.turns.pop_front();
        }
        self.next = if self.turns.is_empty() {
            0
        } else {
            self.ticks.saturating_add(self.interval)
        };
    }
}

/// The named host input and the contacts it moves.
#[derive(Debug)]
pub struct Dial {
    state: Mutex<State>,
    pins: Mutex<[Option<WireSource>; 3]>,
    lazy: Mutex<Option<LazyHandle>>,
    ticks: AtomicU64,
    next: AtomicU64,
}

impl Dial {
    fn new() -> Self {
        Self {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            pins: Mutex::with_rank(LockRank::WIRE, [None, None, None]),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            ticks: AtomicU64::new(0),
            next: AtomicU64::new(0),
        }
    }

    fn publish(&self, state: &State) {
        self.ticks.store(state.ticks, Ordering::Relaxed);
        self.next.store(state.next, Ordering::Relaxed);
    }

    fn drive(&self) {
        let contacts = self.state.lock().contacts();
        let pins = self.pins.lock().clone();
        for (pin, closed) in pins.into_iter().zip(contacts) {
            if let Some(pin) = pin {
                pin.drive(if closed { Drive::Low } else { Drive::HiZ });
            }
        }
    }

    /// Apply a delivered movement. Live hosts post to [`ports::channel`].
    pub fn apply(&self, action: Movement) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = &handle {
            let _ = handle.sync(AccessKind::Guest);
        }
        match action {
            Movement::Forward | Movement::Backward => {
                {
                    let mut s = self.state.lock();
                    s.turns.push_back(action == Movement::Forward);
                    if s.next != 0 {
                        return;
                    }
                    s.next = s.ticks.saturating_add(s.interval);
                    self.publish(&s);
                }
                if let Some(handle) = handle {
                    handle.event_moved();
                }
            }
            Movement::Press | Movement::Release => {
                self.state.lock().pressed = action == Movement::Press;
                self.drive();
            }
        }
    }
}

/// Record/replay for named dials, one [`Movement`] per byte.
pub mod ports {
    use super::{Arc, Dial, Movement, Result};
    use rsemu_core::hosts::{HostKind, HostObjects};
    use rsemu_core::record::{Channel, FnSink, InputSink};

    /// The input kind that lets the host table automatically bind a recorder.
    pub const KIND: HostKind = HostKind::door("rotary", make_sink);

    /// Look up or open the dial, including before a board is built.
    ///
    /// # Errors
    ///
    /// Returns a configuration error on a conflicting host name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Dial>> {
        hosts.open(KIND, name, Dial::new)
    }

    /// The channel for this dial.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// Deliver the movements in order, ignoring unknown input bytes.
    #[must_use]
    pub fn sink(dial: &Arc<Dial>) -> Arc<dyn InputSink> {
        let dial = Arc::clone(dial);
        Arc::new(FnSink::new("rotary", move |payload: &[u8]| {
            for &byte in payload {
                let action = match byte {
                    1 => Movement::Forward,
                    2 => Movement::Backward,
                    3 => Movement::Press,
                    4 => Movement::Release,
                    _ => continue,
                };
                dial.apply(action);
            }
        }))
    }

    fn make_sink(object: &Arc<dyn ::core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Dial>().ok()?))
    }
}

/// A clocked pair of quadrature contacts and a push switch.
#[derive(Debug)]
pub struct Encoder {
    dial: Arc<Dial>,
}

impl Encoder {
    /// Construct an encoder with its named dial and edge interval.
    ///
    /// # Errors
    ///
    /// Rejects invalid properties or two devices using the same dial.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let name = r.or_str("port", DEFAULT_PORT)?;
        let interval = r.or_range("edge-ticks", 1u64, 1..=u64::MAX)?;
        r.finish()?;
        let dial = props.host(ports::KIND, name, Dial::new)?;
        {
            let mut s = dial.state.lock();
            if s.interval != 0 {
                return Err(Error::Config {
                    at: name.into(),
                    message: String::from("this rotary port already has an encoder"),
                });
            }
            s.interval = interval;
            if !s.turns.is_empty() {
                s.next = interval;
                dial.publish(&s);
            }
        }
        Ok(Self { dial })
    }

    /// The dial this encoder samples.
    #[must_use]
    pub fn dial(&self) -> &Arc<Dial> {
        &self.dial
    }
}

impl Device for Encoder {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // A board reset does not move a mechanical dial or release a held switch.
        self.dial.drive();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let i = PINS
            .iter()
            .position(|&p| p == port)
            .ok_or_else(|| Error::Config {
                at: port.into(),
                message: String::from("a rotary encoder drives a, b and push"),
            })?;
        self.dial.pins.lock()[i] = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.dial.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.dial.state.lock();
        w.write_u64(s.ticks)?;
        w.write_u64(s.next)?;
        w.write_u8(s.phase)?;
        w.write_bool(s.pressed)?;
        w.write_seq_len(s.turns.len() as u64)?;
        for &forward in &s.turns {
            w.write_bool(forward)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State {
            interval: self.dial.state.lock().interval,
            ticks: r.read_u64()?,
            next: r.read_u64()?,
            phase: r.read_u8()?,
            pressed: r.read_bool()?,
            turns: VecDeque::new(),
        };
        for _ in 0..r.read_seq_len(1)? {
            s.turns.push_back(r.read_bool()?);
        }
        if s.phase > 3
            || (s.turns.is_empty() && (s.phase != 0 || s.next != 0))
            || (!s.turns.is_empty() && s.next <= s.ticks)
        {
            return Err(Error::State(String::from(
                "invalid rotary encoder phase or deadline",
            )));
        }
        {
            let mut state = self.dial.state.lock();
            *state = s;
            self.dial.publish(&state);
        }
        self.dial.drive();
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.dial.lazy.lock() = Some(handle);
    }

    fn current_tick(&self) -> u64 {
        self.dial.ticks.load(Ordering::Relaxed)
    }

    fn next_event_tick(&self) -> Option<u64> {
        let next = self.dial.next.load(Ordering::Relaxed);
        (next != 0).then_some(next)
    }

    fn advance_to(&self, tick: u64) {
        loop {
            {
                let mut s = self.dial.state.lock();
                if tick < s.ticks {
                    return;
                }
                if s.next == 0 || s.next > tick {
                    s.ticks = tick;
                    self.dial.publish(&s);
                    return;
                }
                s.step();
                self.dial.publish(&s);
            }
            self.dial.drive();
        }
    }

    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl rsemu_core::machine::Instance for Encoder {}

/// Device class for the encoder.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "a quadrature rotary encoder with a push switch",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "named host input (default rotary)",
        },
        PropertySpec {
            name: "edge-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "clock ticks between contact changes (default 1)",
        },
    ],
    construct: |props| Ok(Box::new(Encoder::new(props)?)),
};

/// Register the class.
///
/// # Errors
///
/// Returns a configuration error if the class is already registered.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind the encoder in the machine graph.
///
/// # Errors
///
/// Returns a configuration error if this binding already exists.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Encoder::new(props)?)))
}

/// The properties and contacts for machine validation.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("edge-ticks", ValueKind::Uint).range(1, u64::MAX));
    for pin in PINS {
        schema = schema.port(pin, PortDir::Out);
    }
    schema
}
