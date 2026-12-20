//! Hynitron CST816S/T/D single-point capacitive touch controller.
//!
//! The six-byte report at 0x01 contains gesture, count and 12-bit X/Y.
//! A touch reports a contact (X high bits 7:6 = 10) on each active scan.
//! A release reports 01 and keeps the last position. Even a tap shorter
//! than a scan gets one contact report before its lift. Each report pulses
//! `irq` low. Configure `clock-hz` to match the device's clock domain.
//!
//! The default scan interval is 10 ms and the low pulse lasts 1 ms. After
//! two idle seconds I²C addresses are NACKed until a touch or reset. Write
//! a nonzero value below 0xF0 to DisAutoSleep (0xFE) to stay awake.
//!
//! Sources: Hynitron CST816S register declaration, GestureID to YposL,
//! ChipID, FwVersion, IrqPluseWidth, NorScanPer and AutoSleepTime, and
//! CST816T register description v1.3, DisAutoSleep and IrqPluseWidth.
//! The 0x15 version alias, chip IDs and contact flag follow the board
//! requirements in rsemu/rsemu#297. The model treats a lift within 20
//! pixels as a click (long press from 500 ms), otherwise a swipe along the
//! dominant axis. These thresholds are approximations. No double-click
//! detection, sensor calibration or deep-sleep commands are implemented.

use ::core::fmt;
use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use rsemu_bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use rsemu_bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::Instance;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::sched::{AccessKind, LazyHandle};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Level, WireId, WireSink, WireSource};

/// The class common to all three variants.
pub const CLASS_NAME: &str = "hynitron.cst816s";
/// Default seven-bit slave address.
pub const DEFAULT_ADDRESS: u8 = 0x15;
/// Named host input.
pub const DEFAULT_TOUCH_PORT: &str = "touch";
/// Active-low pulse on a new report.
pub const IRQ_PIN: &str = "irq";
/// Active-low reset.
pub const RESET_PIN: &str = "reset";
/// Number of contacts supported.
pub const POINTS: usize = 1;
const VARIANTS: &[&str] = &["cst816s", "cst816t", "cst816d"];
const MAX_SPAN: u64 = 4096;
const NO_EVENT: u64 = u64::MAX;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Config {
    address: u8,
    width: u16,
    height: u16,
    swap_xy: bool,
    mirror_x: bool,
    mirror_y: bool,
    clock_hz: u64,
    chip_id: u8,
    version: u8,
}

impl Config {
    fn point(self, x: u16, y: u16) -> [u16; 2] {
        let (x, y) = if self.swap_xy { (y, x) } else { (x, y) };
        let x = x.min(self.width - 1);
        let y = y.min(self.height - 1);
        [
            if self.mirror_x { self.width - 1 - x } else { x },
            if self.mirror_y {
                self.height - 1 - y
            } else {
                y
            },
        ]
    }
}

#[derive(Debug)]
struct State {
    cfg: Config,
    ptr: u8,
    select: bool,
    point: [u16; 2],
    origin: [u16; 2],
    start: u64,
    down: bool,
    latched: bool,
    reset: bool,
    asleep: bool,
    report: [u8; 6],
    pulse: u8,
    period: u8,
    timeout: u8,
    disable: u8,
    ticks: u64,
    scan: u64,
    sleep: u64,
    release: u64,
}

impl State {
    fn new(cfg: Config, ticks: u64) -> Self {
        Self {
            cfg,
            ticks,
            ptr: 0,
            select: false,
            point: [0; 2],
            origin: [0; 2],
            start: 0,
            down: false,
            latched: false,
            reset: false,
            asleep: false,
            report: [0; 6],
            pulse: if cfg.chip_id == 0xb4 { 10 } else { 1 },
            period: 1,
            timeout: 2,
            disable: 0,
            scan: NO_EVENT,
            sleep: ticks.saturating_add(2 * cfg.clock_hz),
            release: NO_EVENT,
        }
    }

    fn reset(&mut self, held: bool) {
        let (down, point) = (self.down, self.point);
        *self = Self::new(self.cfg, self.ticks);
        self.reset = held;
        self.down = down;
        self.point = point;
        if held {
            self.sleep = NO_EVENT;
        } else if down {
            self.point_down(point);
        }
    }

    fn next(&self) -> u64 {
        self.scan.min(self.release).min(self.sleep)
    }

    fn delay(&self) -> u64 {
        (self.cfg.clock_hz * u64::from(self.period))
            .div_ceil(100)
            .max(2)
    }

    fn arm_sleep(&mut self) {
        self.sleep = if self.disable == 0 && self.scan == NO_EVENT {
            self.ticks
                .saturating_add(self.cfg.clock_hz * u64::from(self.timeout.max(1)))
        } else {
            NO_EVENT
        };
    }

    fn point_down(&mut self, point: [u16; 2]) {
        self.down = true;
        self.point = point;
        if self.reset {
            return;
        }
        if self.scan == NO_EVENT {
            self.origin = point;
            self.start = self.ticks;
            self.latched = true;
            self.scan = self.ticks.saturating_add(self.delay());
        }
        self.asleep = false;
        self.sleep = NO_EVENT;
    }

    fn gesture(&self) -> u8 {
        let dx = i32::from(self.point[0]) - i32::from(self.origin[0]);
        let dy = i32::from(self.point[1]) - i32::from(self.origin[1]);
        if dx.abs().max(dy.abs()) < 20 {
            if self.ticks.saturating_sub(self.start) >= self.cfg.clock_hz.div_ceil(2) {
                0x0c
            } else {
                5
            }
        } else if dx.abs() > dy.abs() {
            if dx < 0 { 3 } else { 4 }
        } else if dy < 0 {
            1
        } else {
            2
        }
    }

    fn report(&mut self) {
        let contact = self.down || self.latched;
        self.latched = false;
        let [xh, xl] = self.point[0].to_be_bytes();
        let [yh, yl] = self.point[1].to_be_bytes();
        self.report = [
            if contact { 0 } else { self.gesture() },
            u8::from(contact),
            xh | if contact { 0x80 } else { 0x40 },
            xl,
            yh,
            yl,
        ];
        // Keep a high interval for the next falling edge even if the host
        // selected a pulse as long as the scan period.
        let units = if self.cfg.chip_id == 0xb4 {
            10_000
        } else {
            1000
        };
        let width = (self.cfg.clock_hz * u64::from(self.pulse)).div_ceil(units);
        self.release = self.ticks.saturating_add(width.min(self.delay() - 1));
        self.scan = if contact {
            self.ticks.saturating_add(self.delay())
        } else {
            NO_EVENT
        };
        self.arm_sleep();
    }

    fn read(&self, reg: u8) -> u8 {
        match reg {
            1..=6 => self.report[usize::from(reg - 1)],
            0x15 | 0xa9 => self.cfg.version,
            0xa7 => self.cfg.chip_id,
            0xed => self.pulse,
            0xee => self.period,
            0xf9 => self.timeout,
            0xfe => self.disable,
            _ => 0,
        }
    }

    fn write(&mut self, byte: u8) {
        if self.select {
            self.ptr = byte;
            self.select = false;
            return;
        }
        match self.ptr {
            0xed => self.pulse = byte.clamp(1, if self.cfg.chip_id == 0xb4 { 200 } else { 5 }),
            0xee => self.period = byte.clamp(1, 30),
            0xf9 => {
                self.timeout = byte;
                self.arm_sleep();
            }
            0xfe if byte < 0xf0 => {
                self.disable = byte;
                self.arm_sleep();
            }
            _ => {}
        }
        self.ptr = self.ptr.wrapping_add(1);
    }
}

/// A single finger and its I²C-facing controller.
#[derive(Debug)]
pub struct Panel {
    state: Mutex<State>,
    ticks: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    irq: Mutex<Option<WireSource>>,
}

impl Panel {
    fn new() -> Self {
        let cfg = Config {
            width: 240,
            height: 320,
            address: DEFAULT_ADDRESS,
            chip_id: 0xb4,
            clock_hz: 1_000_000,
            swap_xy: false,
            mirror_x: false,
            mirror_y: false,
            version: 1,
        };
        Self {
            state: Mutex::with_rank(LockRank::DEVICE, State::new(cfg, 0)),
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(2 * cfg.clock_hz),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            irq: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next_event.store(s.next(), Ordering::Relaxed);
    }

    fn drive(&self) {
        let low = self.state.lock().release != NO_EVENT;
        let wire = self.irq.lock().clone();
        if let Some(pin) = wire {
            pin.set(Level::from_bool(!low));
        }
    }

    fn change(&self, f: impl FnOnce(&mut State)) {
        let handle = self.lazy.lock().clone();
        if let Some(handle) = &handle {
            let _ = handle.sync(AccessKind::Guest);
        }
        {
            let mut s = self.state.lock();
            f(&mut s);
            self.publish(&s);
        }
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Move the single finger (id 0) in display coordinates.
    pub fn set(&self, id: usize, down: bool, x: u16, y: u16) {
        if id != 0 {
            return;
        }
        self.change(|s| {
            if down {
                s.point_down(s.cfg.point(x, y));
            } else {
                s.down = false;
            }
        });
    }

    /// Press or move the finger.
    pub fn press(&self, x: u16, y: u16) {
        self.set(0, true, x, y);
    }

    /// Lift the finger without moving it.
    pub fn release(&self) {
        self.set(0, false, 0, 0);
    }

    /// Read a register without transferring anything.
    #[must_use]
    pub fn register(&self, reg: u8) -> u8 {
        self.state.lock().read(reg)
    }

    fn advance_to(&self, tick: u64) {
        loop {
            {
                let mut s = self.state.lock();
                if tick < s.ticks {
                    return;
                }
                let next = s.next();
                if next == NO_EVENT || next > tick {
                    s.ticks = tick;
                    self.publish(&s);
                    return;
                }
                s.ticks = next;
                if next == s.release {
                    s.release = NO_EVENT;
                }
                if next == s.scan {
                    s.report();
                }
                if next == s.sleep {
                    s.asleep = true;
                    s.sleep = NO_EVENT;
                }
                self.publish(&s);
            }
            self.drive();
        }
    }
}

impl WireSink for Panel {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.change(|s| {
            if s.reset != level.is_low() {
                s.reset(level.is_low());
            }
        });
        self.drive();
    }
}

impl I2cSlave for Panel {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut s = self.state.lock();
        if address != Address::Seven(s.cfg.address) || s.reset || s.asleep {
            return Ack::Nack;
        }
        s.select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        let moved = {
            let mut s = self.state.lock();
            let before = s.next();
            s.write(byte);
            self.publish(&s);
            s.next() != before
        };
        if moved {
            let handle = self.lazy.lock().clone();
            if let Some(handle) = handle {
                handle.event_moved();
            }
        }
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        s.read(s.ptr)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut s = self.state.lock();
        s.ptr = s.ptr.wrapping_add(1);
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }
    fn peek(&self) -> u8 {
        self.read()
    }
}

/// The build's named touch ports.
///
/// The same shape as `keypad::keys`: a *name* travels from the machine file
/// into the device constructor, and the host and the device resolve it
/// against the build's own [`HostObjects`](rsemu_core::hosts::HostObjects).
///
/// ```text
/// machine file:  object tp "hynitron.cst816s" { bus = "i2c1", touch = "touch" }
/// device:        touch::attach(props, "touch")  ──┐
/// host:          touch::open(&hosts, "touch")   ──┴─► the same Arc<Panel>
/// ```
pub mod touch {
    use super::{POINTS, Panel};
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use rsemu_core::error::Result;
    use rsemu_core::hosts::{HostKind, HostObjects};
    use rsemu_core::props::Props;
    use rsemu_core::record::{Channel, FnSink, InputSink};

    /// The kind a touch port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("cst816s-touch", make_sink);

    /// The touch port `name` refers to in `hosts`, creating it on first
    /// mention. The host side of the rendezvous.
    ///
    /// # Errors
    ///
    /// [`rsemu_core::Error::Config`] if another kind of host object already holds
    /// that name.
    pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Panel>> {
        hosts.open(KIND, name, Panel::new)
    }

    /// The touch port `name` refers to in the build these properties belong
    /// to. The device side, called from `new(props)`; a `Props` that belongs
    /// to no build gets a private panel.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn attach(props: &Props, name: &str) -> Result<Arc<Panel>> {
        props.host(KIND, name, Panel::new)
    }

    /// The touch port called `name`, if it has been opened.
    ///
    /// # Errors
    ///
    /// As [`open`].
    pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Panel>>> {
        hosts.get(KIND, name)
    }

    /// Every open name, in order.
    #[must_use]
    pub fn names(hosts: &HostObjects) -> Vec<String> {
        hosts.names(KIND)
    }

    /// How many bytes one recorded finger movement is: the touch ID, `0` for
    /// up and anything else for down, then X and Y as little-endian `u16`s in
    /// the display's frame.
    ///
    /// A level, like a keypad key's: the payload says where the finger *is*,
    /// and the controller works out press, contact and lift from the change.
    /// A longer payload is several movements, applied in order; a trailing
    /// partial movement is discarded.
    pub const RECORD_BYTES: usize = 6;

    /// One movement, encoded for [`channel`].
    #[must_use]
    pub fn movement(id: u8, down: bool, x: u16, y: u16) -> [u8; RECORD_BYTES] {
        let [x0, x1] = x.to_le_bytes();
        let [y0, y1] = y.to_le_bytes();
        [id, u8::from(down), x0, x1, y0, y1]
    }

    /// The record/replay channel the touch port called `name` is touched
    /// through: `cst816s-touch:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `panel`.
    ///
    /// No rewind hook: a finger is a level, and the level is part of the
    /// machine snapshot a rewind restores.
    #[must_use]
    pub fn sink(panel: &Arc<Panel>) -> Arc<dyn InputSink> {
        let panel = Arc::clone(panel);
        Arc::new(FnSink::new("cst816s-touch", move |payload: &[u8]| {
            let (movements, _partial) = payload.as_chunks::<RECORD_BYTES>();
            for [id, down, x0, x1, y0, y1] in movements {
                let id = usize::from(*id);
                if id < POINTS {
                    panel.set(
                        id,
                        *down != 0,
                        u16::from_le_bytes([*x0, *x1]),
                        u16::from_le_bytes([*y0, *y1]),
                    );
                }
            }
        }))
    }

    /// [`sink`], reached through the erased handle the host-object table
    /// holds, so a sealed table can wire a panel without being told.
    fn make_sink(object: &Arc<dyn ::core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Panel>().ok()?))
    }
}

// ---------------------------------------------------------------------------
// the device
// ---------------------------------------------------------------------------

/// A CST816S touch controller.
pub struct Cst816s {
    panel: Arc<Panel>,
    wires: Arc<SlaveWires>,
    bus: Option<Arc<I2cBus>>,
}

impl fmt::Debug for Cst816s {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Cst816s")
            .field("panel", &self.panel)
            .finish_non_exhaustive()
    }
}

impl Cst816s {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a missing, malformed or unknown property;
    /// [`Error::Config`] if the touch port is already something else.
    pub fn new(props: &Props) -> Result<Cst816s> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(String::from);
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let width = r.or_range("width", 240u64, 1..=MAX_SPAN)? as u16;
        let height = r.or_range("height", 320u64, 1..=MAX_SPAN)? as u16;
        let swap_xy = r.or("swap-xy", false)?;
        let mirror_x = r.or("mirror-x", false)?;
        let mirror_y = r.or("mirror-y", false)?;
        let clock_hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;

        let chip_id = match r.or_enum("variant", "cst816s", VARIANTS)? {
            "cst816t" => 0xb5,
            "cst816d" => 0xb6,
            _ => 0xb4,
        };
        let version = r.or_range("version", 1u64, 0..=255)? as u8;
        let name = r.or_str("touch", DEFAULT_TOUCH_PORT)?;
        r.finish()?;
        let panel = touch::attach(props, name)?;
        let cfg = Config {
            address,
            width,
            height,
            swap_xy,
            mirror_x,
            mirror_y,
            clock_hz,
            chip_id,
            version,
        };
        {
            let mut state = panel.state.lock();
            *state = State::new(cfg, 0);
            panel.publish(&state);
        }
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        Ok(Cst816s::with_panel(panel, bus))
    }

    fn with_panel(panel: Arc<Panel>, bus: Option<Arc<I2cBus>>) -> Cst816s {
        let wires = Arc::new(SlaveWires::new(Arc::clone(&panel) as Arc<dyn I2cSlave>));
        Cst816s { panel, wires, bus }
    }

    /// The panel this device reads: the host end of the seam.
    #[must_use]
    pub fn panel(&self) -> &Arc<Panel> {
        &self.panel
    }

    /// This part as a bus device, for a controller that hands it whole bytes.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.panel) as Arc<dyn I2cSlave>
    }
}

/// The device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,

    summary: "a Hynitron CST816S/T/D single-contact touch controller with auto-sleep",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus it sits on, by name; omit when `scl`/`sda` are wired",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "its seven-bit address (default 0x15)",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the X span it reports, 1 to 4096 (default 240)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "the Y span it reports, 1 to 4096 (default 320)",
        },
        PropertySpec {
            name: "swap-xy",
            kind: ValueKind::Bool,
            required: false,
            summary: "the panel's X runs along the display's Y",
        },
        PropertySpec {
            name: "mirror-x",
            kind: ValueKind::Bool,
            required: false,
            summary: "the panel's X runs backwards (applied after swap-xy)",
        },
        PropertySpec {
            name: "mirror-y",
            kind: ValueKind::Bool,
            required: false,
            summary: "the panel's Y runs backwards (applied after swap-xy)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the frequency of its clock domain, for the scan and sleep timers (default 1 MHz)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "chip model: cst816s (default), cst816t or cst816d",
        },
        PropertySpec {
            name: "version",
            kind: ValueKind::Uint,
            required: false,
            summary: "version read at 0x15 and 0xa9 (default 1)",
        },
        PropertySpec {
            name: "touch",
            kind: ValueKind::Str,
            required: false,
            summary: "the host touch port fingers arrive through (default \"touch\")",
        },
    ],
    construct: |props| Ok(Box::new(Cst816s::new(props)?)),
};

impl Device for Cst816s {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The one outward action: joining the bus.
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut s = self.panel.state.lock();
            let held = s.reset;
            s.reset(held);
            self.panel.publish(&s);
        }
        self.panel.drive();
        self.wires.reset();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let pins = self.wires.snapshot();
        let s = self.panel.state.lock();
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        for coord in s.point.into_iter().chain(s.origin) {
            w.write_u16(coord)?;
        }
        w.write_u64(s.start)?;
        for flag in [s.down, s.latched, s.reset, s.asleep] {
            w.write_bool(flag)?;
        }
        w.write_all(&s.report)?;
        for v in [s.pulse, s.period, s.timeout, s.disable] {
            w.write_u8(v)?;
        }
        for tick in [s.ticks, s.scan, s.sleep, s.release] {
            w.write_u64(tick)?;
        }
        pins.write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let cfg = self.panel.state.lock().cfg;
        let mut s = State::new(cfg, 0);
        s.ptr = r.read_u8()?;
        s.select = r.read_bool()?;
        s.point = [r.read_u16()?, r.read_u16()?];
        s.origin = [r.read_u16()?, r.read_u16()?];
        s.start = r.read_u64()?;
        s.down = r.read_bool()?;
        s.latched = r.read_bool()?;
        s.reset = r.read_bool()?;
        s.asleep = r.read_bool()?;
        s.report.copy_from_slice(r.take(6)?);
        s.pulse = r.read_u8()?;
        s.period = r.read_u8()?;
        s.timeout = r.read_u8()?;
        s.disable = r.read_u8()?;
        s.ticks = r.read_u64()?;
        s.scan = r.read_u64()?;
        s.sleep = r.read_u64()?;
        s.release = r.read_u64()?;
        if s.pulse == 0 || s.period == 0 || (s.next() != NO_EVENT && s.next() <= s.ticks) {
            return Err(Error::State(String::from("invalid CST816 timing")));
        }
        let pins = SlaveWiresState::read(r)?;
        {
            let mut state = self.panel.state.lock();
            *state = s;
            self.panel.publish(&state);
        }
        self.wires.restore(pins);
        self.panel.drive();
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        match port {
            line::SCL_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SCL, sources),
                line: line::SCL,
            }),
            line::SDA_NAME => Some(SinkPin {
                sink: self.wires.sink(line::SDA, sources),
                line: line::SDA,
            }),
            RESET_PIN => Some(SinkPin {
                sink: self.panel.clone(),
                line: 0,
            }),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            line::SCL_NAME => self.wires.connect(line::SCL, source),
            line::SDA_NAME => self.wires.connect(line::SDA, source),
            IRQ_PIN => *self.panel.irq.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: alloc::format!(
                        "a CST816S has `{IRQ_PIN}`, and `{}`/`{}` when its I2C is wired",
                        line::SCL_NAME,
                        line::SDA_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.panel.drive();
        } else {
            self.wires.announce();
        }
    }
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.panel.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.panel.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.panel.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.panel.lazy.lock() = Some(handle);
    }
}

impl Instance for Cst816s {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Cst816s::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> rsemu_core::machine::validate::ClassSchema {
    use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("width", ValueKind::Uint).range(1, MAX_SPAN))
        .prop(PropSchema::new("height", ValueKind::Uint).range(1, MAX_SPAN))
        .prop(PropSchema::new("swap-xy", ValueKind::Bool))
        .prop(PropSchema::new("mirror-x", ValueKind::Bool))
        .prop(PropSchema::new("mirror-y", ValueKind::Bool))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .prop(PropSchema::new("variant", ValueKind::Str).values(VARIANTS))
        .prop(PropSchema::new("version", ValueKind::Uint).range(0, 0xff))
        .port(RESET_PIN, PortDir::In)
        .prop(PropSchema::new("touch", ValueKind::Str))
        .port(IRQ_PIN, PortDir::Out)
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
}

#[cfg(test)]
mod tests;
