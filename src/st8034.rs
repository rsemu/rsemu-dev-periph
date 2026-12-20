//! ST8034HN and ST8034AT smartcard interfaces.
//!
//! The interface sits between a USART (end A of `link`) and a board's
//! card model (end B of `card`). Wire `rst` to the card to trigger its ATR.
//! Both UARTs exchange whole characters. The USART owns framing and any
//! smartcard echo. The card owns the ATR, protocol and application.
//!
//! `cmdvccn` is active low, `rstin` high releases reset. The socket switch
//! can drive `presn` low or `pres` high. On a resolved net use a pull-up on
//! the open-drain `offn` interrupt. `fault` injects a session fault. Drive
//! `cmdvccn` high to rearm after a fault or removal.
//!
//! Supply a scheduler clock and set `clock-hz` to its frequency. Feed edges
//! into `clkin`, or set `clkin-hz` to model a fixed input clock. The latter
//! consumes scheduler events only when `clk` is connected and running.
//! The HN supports `clkdiv1`, `clkdiv2`, `vcc-sel1`, `vcc-sel2` and two
//! bidirectional AUX paths. The AT uses one `clkdiv` and selects the supply
//! from the duration of the high pulse on `cmdvccn`.
//!
//! Digital timing uses the nominal internal oscillators and the midpoint
//! of the t4 window. Voltage ramps, current, analog faults and oscillator
//! startup detection are outside this model.
//!
//! Sources are ST's [ST8034HN](https://www.st.com/resource/en/datasheet/st8034hn.pdf)
//! §§6.3–6.11, Tables 12–13 and [ST8034AT](https://www.st.com/resource/en/datasheet/st8034at.pdf)
//! §§6.3–6.10, Table 13.

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use rsemu_bus::uart::{LinkEnd, Side, links};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use rsemu_core::error::{Error, Result};
use rsemu_core::host::chardev::CharDevice;
use rsemu_core::machine::realize::Instance;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::sched::{AccessKind, LazyHandle};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Drive, Level, NetMode, WireId, WireSink, WireSource};

/// Registry name.
pub const CLASS_NAME: &str = "st.st8034";
const VARIANTS: &[&str] = &["st8034hn", "st8034at"];
const NEVER: u64 = u64::MAX;
const OSC: u64 = 2_700_000;
const SLOW: u64 = 150_000;
const INPUTS: &[&str] = &[
    "cmdvccn", "rstin", "pres", "presn", "fault", "clkin", "clkdiv1", "clkdiv2", "vcc-sel1",
    "vcc-sel2",
];
const OUTPUTS: &[&str] = &["vcc", "io-enable", "clk", "rst", "offn"];
const AUX: &[&str] = &["aux1uc", "aux1", "aux2uc", "aux2"];
const PINS: usize = OUTPUTS.len() + AUX.len();
const CLK: usize = 2;
const OFFN: usize = 4;

#[derive(Clone, Copy, Debug)]
struct Config {
    at: bool,
    hz: u64,
    clkin_hz: u64,
    present: bool,
    div: [bool; 2],
    sel: [bool; 2],
}

impl Config {
    fn ticks(self, count: u64, rate: u64) -> u64 {
        (self.hz * count).div_ceil(rate)
    }
}

// The highest contact already enabled. Shutdown traverses the same
// contacts in reverse, even for a request partway through activation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
enum Stage {
    Idle,
    Starting,
    Supply,
    Data,
    Clock,
    Reset,
}
use Stage::*;
const STAGES: [Stage; 6] = [Idle, Starting, Supply, Data, Clock, Reset];

#[derive(Clone, Copy, Debug)]
struct State {
    tick: u64,
    start: u64,
    high_since: u64,
    debounce: u64,
    next_clock: u64,
    fraction: u64,
    stage: Stage,
    stopping: bool,
    present: bool,
    cmd_high: bool,
    rstin: bool,
    fault: bool,
    tripped: bool,
    div: [bool; 2],
    sel: [bool; 2],
    clkin: bool,
    clock: bool,
    divisor: u8,
    edges: u8,
    aux: [bool; 4],
    toward_card: bool,
    blocked: Option<u8>,
}

impl State {
    fn new(cfg: Config) -> Self {
        Self {
            tick: 0,
            start: 0,
            high_since: 0,
            debounce: NEVER,
            next_clock: NEVER,
            fraction: 0,
            stage: Idle,
            stopping: false,
            present: cfg.present,
            cmd_high: true,
            rstin: false,
            fault: false,
            tripped: false,
            div: cfg.div,
            sel: cfg.sel,
            clkin: false,
            clock: false,
            divisor: 1,
            edges: 0,
            aux: [true; 4],
            toward_card: true,
            blocked: None,
        }
    }

    fn card_ok(&self) -> bool {
        self.present && self.debounce == NEVER && !self.tripped
    }

    fn ready(&self) -> bool {
        self.stage == Reset && self.rstin && !self.stopping
    }

    fn voltage(&self) -> u16 {
        if self.stage < Supply {
            0
        } else if !self.sel[0] {
            1800
        } else if self.sel[1] {
            5000
        } else {
            3000
        }
    }

    fn command(&mut self, cfg: Config, high: bool) {
        if self.cmd_high == high {
            return;
        }
        self.cmd_high = high;
        if high {
            self.high_since = self.tick;
            self.tripped = false;
            self.stop();
        } else if self.fault || !self.card_ok() {
            self.tripped = true;
        } else if self.stage == Idle {
            if cfg.at {
                // The AT guarantees 3 V below 15 ms and 5 V above 30 ms.
                // Choose 3 V in the unspecified interval.
                self.sel = [true, self.tick - self.high_since >= cfg.ticks(30, 1000)];
            }
            self.stage = Starting;
            self.start = self.tick;
        }
    }

    fn stop(&mut self) {
        if self.stopping {
            return;
        }
        if self.stage < Supply {
            self.stage = Idle;
        } else {
            self.stopping = true;
            self.start = self.tick;
        }
    }

    fn trip(&mut self) {
        if !self.cmd_high {
            self.tripped = true;
            self.stop();
        }
    }

    fn sequence(&self, cfg: Config) -> u64 {
        if self.stopping {
            // t11..t14, measured from the rising edge of CMDVCC.
            let cycles = match self.stage {
                Reset => 3,
                Clock => 35,
                Data => 67,
                Supply => 99,
                _ => return NEVER,
            };
            self.start.saturating_add(cfg.ticks(cycles, OSC))
        } else {
            // t2..t5 relative to t1, where T = 64 fast oscillator cycles.
            let cycles = match self.stage {
                Starting => 0,
                Supply => 17 * 32,
                Data => 20 * 32,
                Clock => 23 * 32,
                _ => return NEVER,
            };
            self.start
                .saturating_add(cfg.ticks(384, SLOW))
                .saturating_add(cfg.ticks(cycles, OSC))
        }
    }

    fn transition(&mut self) {
        self.stage = if self.stopping {
            match self.stage {
                Reset => Clock,
                Clock => Data,
                Data => Supply,
                _ => {
                    self.stopping = false;
                    Idle
                }
            }
        } else {
            match self.stage {
                Starting => Supply,
                Supply => Data,
                Data => Clock,
                Clock => Reset,
                other => other,
            }
        };
        if self.stage < Clock {
            self.clock = false;
            self.edges = 0;
            self.next_clock = NEVER;
            self.fraction = 0;
        }
    }

    fn edge(&mut self, cfg: Config, high: bool) {
        if self.clkin == high {
            return;
        }
        self.clkin = high;
        if self.stage < Clock {
            return;
        }
        if self.edges > 0 {
            self.edges -= 1;
            if self.edges != 0 {
                return;
            }
        } else if !high {
            return;
        }
        self.clock = !self.clock;
        // Finish a whole period before accepting a divider change.
        if self.clock {
            self.divisor = if cfg.at {
                if self.div[0] { 2 } else { 1 }
            } else {
                match self.div {
                    [false, false] => 8,
                    [false, true] => 4,
                    [true, true] => 2,
                    [true, false] => 1,
                }
            };
        }
        self.edges = self.divisor;
    }

    fn schedule_clock(&mut self, cfg: Config) {
        let rate = 2 * cfg.clkin_hz;
        self.fraction += cfg.hz;
        self.next_clock = self.tick.saturating_add(self.fraction / rate);
        self.fraction %= rate;
    }

    fn next(&self, cfg: Config) -> u64 {
        self.sequence(cfg).min(self.debounce).min(self.next_clock)
    }

    fn input(&mut self, cfg: Config, name: &str, high: bool) {
        match name {
            "cmdvccn" => self.command(cfg, high),
            "rstin" => self.rstin = high,
            "pres" | "presn" => {
                let present = high == (name == "pres");
                if self.present != present {
                    self.present = present;
                    if present {
                        self.debounce = self.tick.saturating_add(cfg.ticks(640, SLOW));
                    } else {
                        self.debounce = NEVER;
                        self.trip();
                    }
                }
            }
            "fault" => {
                self.fault = high;
                if high {
                    self.trip();
                }
            }
            "clkin" if cfg.clkin_hz == 0 => self.edge(cfg, high),
            "clkdiv1" => self.div[0] = high,
            "clkdiv2" if !cfg.at => self.div[1] = high,
            "vcc-sel1" if !cfg.at => self.sel[0] = high,
            "vcc-sel2" if !cfg.at => self.sel[1] = high,
            _ => {}
        }
    }
}

#[derive(Debug)]
struct Interface {
    cfg: Config,
    state: Mutex<State>,
    outputs: Mutex<[Option<WireSource>; PINS]>,
    mcu: Arc<LinkEnd>,
    card: Arc<LinkEnd>,
    lazy: Mutex<Option<LazyHandle>>,
    ticks: AtomicU64,
    next: AtomicU64,
    serial: AtomicU64,
    restoring: AtomicBool,
}

impl Interface {
    fn publish(&self, s: &State) {
        self.ticks.store(s.tick, Ordering::Relaxed);
        self.next.store(s.next(self.cfg), Ordering::Relaxed);
    }

    fn arrived(&self) {
        // A link can call back with the sender's own lock held. Do no
        // transfers until the scheduler advances this device.
        self.serial.fetch_min(
            self.ticks.load(Ordering::Relaxed).saturating_add(1),
            Ordering::Relaxed,
        );
        if let Some(handle) = self.lazy.lock().as_ref() {
            handle.event_moved();
        }
    }

    fn discard(&self) {
        self.serial.store(NEVER, Ordering::Relaxed);
        let mut buf = [0; 128];
        for end in [&self.mcu, &self.card] {
            while end.read(&mut buf) == buf.len() {}
        }
    }

    fn character(&self) {
        self.serial.store(NEVER, Ordering::Relaxed);
        let (ready, mut toward_card, blocked) = {
            let mut s = self.state.lock();
            (s.ready(), s.toward_card, s.blocked.take())
        };
        if !ready {
            self.discard();
            return;
        }
        // Only one direction drives the shared I/O per character. Alternate
        // priority for simultaneous arrivals and retry a refused byte first.
        let mut byte = [blocked.unwrap_or(0)];
        for _ in 0..2 {
            let (src, dst) = if toward_card {
                (&self.mcu, &self.card)
            } else {
                (&self.card, &self.mcu)
            };
            if blocked.is_some() || src.read(&mut byte) != 0 {
                let sent = dst.write(&byte) != 0;
                let mut s = self.state.lock();
                s.blocked = (!sent).then_some(byte[0]);
                s.toward_card = toward_card != sent;
                break;
            }
            toward_card = !toward_card;
        }
        if self.mcu.pending() != 0
            || self.card.pending() != 0
            || self.state.lock().blocked.is_some()
        {
            self.arrived();
        }
    }

    // Sample only the external drivers on a bidirectional connection.
    // A resolved net sends no edge when a card starts holding AUX low
    // while our own output is already clamping it low.
    fn aux_level(&self, i: usize) -> Option<bool> {
        let pin = self.outputs.lock()[OUTPUTS.len() + i].clone()?;
        let wire = pin.wire();
        if wire.sources().len() < 2 || !matches!(wire.mode(), NetMode::Resolved(_)) {
            return None;
        }
        Some(!wire.sources().iter().any(|&id| {
            id != pin.id() && wire.drive_of(id).and_then(Drive::level) == Some(Level::Low)
        }))
    }

    fn drive(&self, index: usize) {
        let Some(pin) = self.outputs.lock()[index].clone() else {
            return;
        };
        let high = {
            let s = *self.state.lock();
            match index {
                0 => s.stage >= Supply,
                1 => s.stage >= Data,
                CLK => s.clock,
                3 => s.stage == Reset && s.rstin,
                OFFN => s.card_ok(),
                _ => {
                    let i = index - OUTPUTS.len();
                    if s.stage < Data {
                        i.is_multiple_of(2) // MCU pull-up, card clamped to ground
                    } else {
                        self.aux_level(i ^ 1).unwrap_or(s.aux[i ^ 1])
                    }
                }
            }
        };
        let level = Level::from_bool(high);
        if index >= OFFN && matches!(pin.wire().mode(), NetMode::Resolved(_)) {
            pin.drive(Drive::open_drain(level));
        } else {
            // Level-only connections assume the internal pull-up.
            pin.set(level);
        }
    }

    fn drive_all(&self) {
        for i in 0..PINS {
            self.drive(i);
        }
    }

    fn advance(&self, target: u64) {
        loop {
            let serial = self.serial.load(Ordering::Relaxed);
            let (now, contacts, reset_changed, edge) = {
                let mut s = self.state.lock();
                if target < s.tick {
                    return;
                }
                let sequence = s.sequence(self.cfg);
                let now = s.next(self.cfg).min(serial);
                if now > target || now == NEVER {
                    s.tick = target;
                    self.publish(&s);
                    return;
                }
                s.tick = now;
                let contacts = now == s.debounce || now == sequence;
                let was_ready = s.ready();
                let was_clock = s.clock;
                if now == s.debounce {
                    s.debounce = NEVER;
                }
                if now == sequence {
                    s.transition();
                    if s.stage == Clock
                        && !s.stopping
                        && self.cfg.clkin_hz != 0
                        && self.outputs.lock()[CLK].is_some()
                    {
                        s.clkin = false;
                        s.schedule_clock(self.cfg);
                    }
                }
                if now == s.next_clock {
                    let high = !s.clkin;
                    s.edge(self.cfg, high);
                    s.schedule_clock(self.cfg);
                }
                let reset_changed = was_ready != s.ready();
                if reset_changed {
                    s.blocked = None;
                }
                self.publish(&s);
                (now, contacts, reset_changed, was_clock != s.clock)
            };
            // Discard pre-reset traffic before the card sees the rising
            // edge. Its reset callback can put an ATR on the link at once.
            if reset_changed {
                self.discard();
            }
            if contacts {
                self.drive_all();
            } else if edge {
                self.drive(CLK);
            }
            if now == serial && !reset_changed {
                self.character();
            }
        }
    }

    fn aux(&self, src: WireId, i: usize, level: Level) {
        if self.cfg.at || i >= AUX.len() {
            return;
        }
        let output = self.outputs.lock()[OUTPUTS.len() + i].clone();
        if output.as_ref().is_some_and(|pin| pin.id() == src) {
            return;
        }
        if self.aux_level(i).is_none() {
            self.state.lock().aux[i] = level.is_high();
        }
        self.drive(OUTPUTS.len() + (i ^ 1));
        self.drive(OUTPUTS.len() + i);
    }
}

impl WireSink for Interface {
    fn set_level(&self, src: WireId, line: u32, level: Level) {
        // Every input is saved. A neighbour restoring its old levels must
        // not restart activation or discard a queued reply on a false edge.
        if self.restoring.load(Ordering::Relaxed) {
            return;
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = &handle {
            let _ = handle.sync(AccessKind::Guest);
        }
        let Some(&name) = INPUTS.get(line as usize) else {
            self.aux(src, line as usize - INPUTS.len(), level);
            return;
        };
        let reset_changed = {
            let mut s = self.state.lock();
            let was_ready = s.ready();
            s.input(self.cfg, name, level.is_high());
            let changed = s.ready() != was_ready;
            if changed {
                s.blocked = None;
            }
            self.publish(&s);
            changed
        };
        if reset_changed {
            self.discard();
        }
        if name == "clkin" {
            self.drive(CLK);
        } else {
            self.drive_all();
        }
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }
}

/// Digital card interface with one UART link on either side.
#[derive(Debug)]
pub struct St8034 {
    inner: Arc<Interface>,
}

impl St8034 {
    /// Join the two serial links named by `link` and `card`.
    ///
    /// # Errors
    ///
    /// Invalid properties, a shared name for the two links or an input
    /// clock too fast for the selected scheduler domain.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let link = r.require_str("link")?;
        let card = r.require_str("card")?;
        let at = r.or_enum("variant", VARIANTS[0], VARIANTS)? == VARIANTS[1];
        let hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;
        let cfg = Config {
            at,
            hz,
            clkin_hz: r.or_range("clkin-hz", 0u64, 0..=hz / 2)?,
            present: r.or("present", true)?,
            div: [r.or("clkdiv1", !at)?, r.or("clkdiv2", false)?],
            sel: [r.or("vcc-sel1", true)?, r.or("vcc-sel2", false)?],
        };
        r.finish()?;
        if link == card {
            return Err(Error::Config {
                at: CLASS_NAME.to_string(),
                message: "link and card must name different UART links".to_string(),
            });
        }
        let inner = Arc::new(Interface {
            cfg,
            state: Mutex::with_rank(LockRank::DEVICE, State::new(cfg)),
            outputs: Mutex::with_rank(LockRank::WIRE, ::core::array::from_fn(|_| None)),
            mcu: links::attach(props, link)?.end(Side::B),
            card: links::attach(props, card)?.end(Side::A),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            ticks: AtomicU64::new(0),
            next: AtomicU64::new(NEVER),
            serial: AtomicU64::new(NEVER),
            restoring: AtomicBool::new(false),
        });
        for end in [&inner.mcu, &inner.card] {
            let weak = Arc::downgrade(&inner);
            end.on_arrival(Arc::new(move || {
                if let Some(inner) = weak.upgrade() {
                    inner.arrived();
                }
            }));
        }
        Ok(Self { inner })
    }

    /// The selected card supply in mV, zero while the supply is off.
    #[must_use]
    pub fn card_mv(&self) -> u16 {
        self.inner.state.lock().voltage()
    }
}

fn output(port: &str) -> Option<usize> {
    OUTPUTS.iter().chain(AUX).position(|name| *name == port)
}

impl Device for St8034 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let inner = &self.inner;
        inner.restoring.store(false, Ordering::Relaxed);
        {
            let mut s = inner.state.lock();
            *s = State::new(inner.cfg);
            inner.publish(&s);
        }
        inner.discard();
        inner.drive_all();
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let port = match port {
            "clkdiv" => "clkdiv1",
            "vcc-sel" => "vcc-sel2",
            other => other,
        };
        let line = INPUTS.iter().chain(AUX).position(|name| *name == port)?;
        Some(SinkPin {
            sink: self.inner.clone(),
            line: line as u32,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let index = output(port).ok_or_else(|| Error::Config {
            at: port.to_string(),
            message: "unknown ST8034 output".to_string(),
        })?;
        self.inner.outputs.lock()[index] = Some(source);
        Ok(())
    }

    fn announce(&self, port: &str) {
        if let Some(index) = output(port) {
            self.inner.drive(index);
        }
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.inner.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.inner.advance(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        let next = self
            .inner
            .next
            .load(Ordering::Relaxed)
            .min(self.inner.serial.load(Ordering::Relaxed));
        (next != NEVER).then_some(next)
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.inner.lazy.lock() = Some(handle);
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.inner.state.lock();
        for value in [
            s.tick,
            s.start,
            s.high_since,
            s.debounce,
            s.next_clock,
            s.fraction,
            self.inner.serial.load(Ordering::Relaxed),
        ] {
            w.write_u64(value)?;
        }
        w.write_u8(s.stage as u8)?;
        for flag in [
            s.stopping, s.present, s.cmd_high, s.rstin, s.fault, s.tripped, s.div[0], s.div[1],
            s.sel[0], s.sel[1], s.clkin, s.clock,
        ] {
            w.write_bool(flag)?;
        }
        w.write_u8(s.divisor)?;
        w.write_u8(s.edges)?;
        for bit in s.aux {
            w.write_bool(bit)?;
        }
        w.write_bool(s.toward_card)?;
        w.write_bool(s.blocked.is_some())?;
        w.write_u8(s.blocked.unwrap_or(0))?;
        self.inner.mcu.save_in_flight(w)?;
        self.inner.card.save_in_flight(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = self.inner.cfg;
        let invalid = || Error::State(String::from("invalid ST8034 state"));
        let mut s = State::new(cfg);
        s.tick = r.read_u64()?;
        s.start = r.read_u64()?;
        s.high_since = r.read_u64()?;
        s.debounce = r.read_u64()?;
        s.next_clock = r.read_u64()?;
        s.fraction = r.read_u64()?;
        let serial = r.read_u64()?;
        s.stage = *STAGES.get(usize::from(r.read_u8()?)).ok_or_else(invalid)?;
        s.stopping = r.read_bool()?;
        s.present = r.read_bool()?;
        s.cmd_high = r.read_bool()?;
        s.rstin = r.read_bool()?;
        s.fault = r.read_bool()?;
        s.tripped = r.read_bool()?;
        s.div = [r.read_bool()?, r.read_bool()?];
        s.sel = [r.read_bool()?, r.read_bool()?];
        s.clkin = r.read_bool()?;
        s.clock = r.read_bool()?;
        s.divisor = r.read_u8()?;
        s.edges = r.read_u8()?;
        for bit in &mut s.aux {
            *bit = r.read_bool()?;
        }
        s.toward_card = r.read_bool()?;
        s.blocked = r.read_bool()?.then_some(r.read_u8()?);
        if s.start > s.tick
            || s.high_since > s.tick
            || s.next(cfg).min(serial) <= s.tick
            || !matches!(s.divisor, 1 | 2 | 4 | 8)
            || s.edges > s.divisor
            || (s.stopping && s.stage < Supply)
            || (s.stage < Clock && (s.clock || s.edges != 0 || s.next_clock != NEVER))
            || (cfg.clkin_hz == 0 && s.next_clock != NEVER)
            || s.fraction >= (2 * cfg.clkin_hz).max(1)
            || (s.blocked.is_some() && (!s.ready() || serial == NEVER))
        {
            return Err(invalid());
        }
        self.inner.mcu.load_in_flight(r)?;
        self.inner.card.load_in_flight(r)?;
        *self.inner.state.lock() = s;
        self.inner.serial.store(serial, Ordering::Relaxed);
        self.inner.publish(&s);
        self.inner.restoring.store(true, Ordering::Relaxed);
        Ok(())
    }

    fn after_load(&self) {
        self.inner.restoring.store(false, Ordering::Relaxed);
        self.inner.drive_all();
    }
}

impl Instance for St8034 {}

/// Class descriptor for both packages.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "ST8034HN/AT smartcard interface with power sequencing and UART links",
    properties: &[
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: true,
            summary: "UART link to the USART (interface on end B)",
        },
        PropertySpec {
            name: "card",
            kind: ValueKind::Str,
            required: true,
            summary: "UART link to the card (interface on end A)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "st8034hn (default) or st8034at",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "sequencer clock domain frequency in Hz (default 1000000)",
        },
        PropertySpec {
            name: "clkin-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "fixed input clock in Hz, or 0 for the clkin pin (default)",
        },
        PropertySpec {
            name: "present",
            kind: ValueKind::Bool,
            required: false,
            summary: "card already inserted at power-up (default true)",
        },
        PropertySpec {
            name: "clkdiv1",
            kind: ValueKind::Bool,
            required: false,
            summary: "CLKDIV1, or CLKDIV on AT (defaults to undivided)",
        },
        PropertySpec {
            name: "clkdiv2",
            kind: ValueKind::Bool,
            required: false,
            summary: "HN CLKDIV2 strap (default false)",
        },
        PropertySpec {
            name: "vcc-sel1",
            kind: ValueKind::Bool,
            required: false,
            summary: "HN VCC_SEL1, low selects 1.8 V (default true)",
        },
        PropertySpec {
            name: "vcc-sel2",
            kind: ValueKind::Bool,
            required: false,
            summary: "HN VCC_SEL2, low selects 3 V, high selects 5 V (default false)",
        },
    ],
    construct: |props| Ok(Box::new(St8034::new(props)?)),
};

/// Add this class to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind this class into the machine graph.
///
/// # Errors
///
/// If the name is already bound.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(St8034::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> rsemu_core::machine::validate::ClassSchema {
    use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("link", ValueKind::Str).required())
        .prop(PropSchema::new("card", ValueKind::Str).required())
        .prop(PropSchema::new("variant", ValueKind::Str).values(VARIANTS))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .prop(PropSchema::new("clkin-hz", ValueKind::Uint).range(0, u64::from(u32::MAX) / 2))
        .prop(PropSchema::new("present", ValueKind::Bool))
        .prop(PropSchema::new("clkdiv1", ValueKind::Bool))
        .prop(PropSchema::new("clkdiv2", ValueKind::Bool))
        .prop(PropSchema::new("vcc-sel1", ValueKind::Bool))
        .prop(PropSchema::new("vcc-sel2", ValueKind::Bool))
        .port("clkdiv", PortDir::In)
        .port("vcc-sel", PortDir::In);
    for &port in INPUTS {
        schema = schema.port(port, PortDir::In);
    }
    for &port in OUTPUTS {
        schema = schema.port(port, PortDir::Out);
    }
    for &port in AUX {
        schema = schema.port(port, PortDir::InOut);
    }
    schema
}

#[cfg(test)]
mod tests;
