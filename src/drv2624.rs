//! TI DRV2624 haptic driver on I²C. The DRV2625 variant shares the control
//! registers and reports its own chip ID. Use a clock domain matching
//! `clock-hz` (default 1 MHz) for the scheduler to finish an effect.
//!
//! A write selects an 8-bit register. Successive bytes advance the register
//! except at FF, where they advance the 1 KiB waveform RAM pointer instead.
//! FD/FE select its high and low bytes. Here RAM addresses wrap at 1 KiB.
//! The RAM port and sequencer are also available on the DRV2625 variant as a
//! model extension for boards whose exact part is unknown (rsemu/rsemu#249).
//!
//! `vibrating` reports active playback, including waits within a sequence.
//! The duration is computed at GO from the RAM library, loop counts and waits.
//! RTP lasts until stopped. A change of mode or trigger cancels playback.
//! The model accepts GO even in the reset pin mode since there is no external
//! trigger input. There is no mechanical simulation or sample output.
//! Diagnostics and calibration finish successfully after a nominal 10 ms,
//! retaining calibration registers. DRV2625 ROM effects use the same nominal
//! duration. The enabled interrupt function drives `int` active low.
//!
//! Sources: TI DRV2624 SLOS893D §§7.6.9, 8 (RAM format, controls and reset
//! values), DRV2625 SLOS949C §8 (ID and library control) and the bus trace
//! from rsemu/rsemu#249.

use ::core::fmt;
use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;

use rsemu_bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::Instance;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::sched::{AccessKind, LazyHandle};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Level, WireSource};

/// Class name for both variants.
pub const CLASS_NAME: &str = "ti.drv2624";
/// Seven-bit I²C slave address.
pub const DEFAULT_ADDRESS: u8 = 0x5a;
/// Active-high playback indicator.
pub const VIBRATING_PIN: &str = "vibrating";
/// Active-low TRIG/INTZ when configured for interrupts.
pub const INT_PIN: &str = "int";

const STATUS: usize = 1;
const MASK: usize = 2;
const MODE: usize = 7;
const GO: usize = 0x0c;
const DONE: u8 = 8;
const PROGRAM_ERROR: u8 = 16;
const NEVER: u64 = u64::MAX;
const RAM_SIZE: usize = 1024;
const REG_COUNT: usize = 0x31;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u8; REG_COUNT],
    ram: [u8; RAM_SIZE],
    addr: u16,
    ptr: u8,
    select: bool,
    tick: u64,
    end: u64,
}

impl State {
    fn new(id: u8, tick: u64) -> Self {
        let mut regs = [0; REG_COUNT];
        regs[0] = id;
        regs[MASK] = 0x18;
        regs[7..=15].copy_from_slice(&[0x44, 0x88, 0, 0x92, 0x8d, 0, 0, 0x7f, 1]);
        regs[0x1f..=0x25].copy_from_slice(&[0x3f, 0x89, 0x0d, 0x6d, 0x36, 0x64, 0x80]);
        regs[0x27..=0x2a].copy_from_slice(&[0x10, 0x11, 0x0c, 2]);
        regs[0x2f] = 0xc6;
        Self {
            regs,
            ram: [0; RAM_SIZE],
            addr: 0,
            ptr: 0,
            select: false,
            tick,
            end: NEVER,
        }
    }

    fn value(&self, reg: u8) -> u8 {
        match reg {
            0xfd => (self.addr >> 8) as u8,
            0xfe => self.addr as u8,
            0xff => self.ram[usize::from(self.addr)],
            _ => self.regs.get(usize::from(reg)).copied().unwrap_or(0),
        }
    }

    fn step(&mut self) {
        if self.ptr == 0xff {
            self.addr = (self.addr + 1) % RAM_SIZE as u16;
        } else {
            self.ptr += 1;
        }
    }

    // None means repeat until explicitly stopped. Invalid effect boundaries
    // are rejected before they can reach the waveform data.
    fn sequence_ms(&self) -> ::core::result::Result<Option<u64>, ()> {
        let interval = if self.regs[0x0d] & 0x20 == 0 { 5 } else { 1 };
        let mut ms = 0;
        for (i, &entry) in self.regs[0x0f..=0x16].iter().enumerate() {
            if entry == 0 {
                break;
            }
            let repeats = (self.regs[0x17 + i / 4] >> (2 * (i % 4))) & 3;
            let duration = if entry & 0x80 != 0 {
                u64::from(entry & 0x7f) * 10
            } else if self.regs[0] == 0x13 && self.regs[0x0d] & 0x80 != 0 {
                10
            } else {
                let h = 1 + 3 * usize::from(entry - 1);
                let start = usize::from(u16::from_be_bytes([self.ram[h], self.ram[h + 1]]));
                let config = self.ram[h + 2];
                let size = usize::from(config & 31);
                if size == 0 || size % 2 != 0 {
                    return Err(());
                }
                let data = self.ram.get(start..start + size).ok_or(())?;
                let loops = config >> 5;
                if loops == 7 {
                    return Ok(None);
                }
                let ticks: u64 = data
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|pair| u64::from(pair[1]))
                    .sum();
                ticks * interval * u64::from(1 + loops)
            };
            ms += duration * u64::from(1 + repeats);
        }
        let loops = self.regs[0x19] & 7;
        Ok((loops != 7).then_some(ms * u64::from(1 + loops)))
    }

    fn stop(&mut self) {
        self.regs[GO] = 0;
        self.end = NEVER;
    }

    fn go(&mut self, hz: u64) {
        if self.regs[GO] == 1 {
            return;
        }
        let duration = match self.regs[MODE] & 3 {
            0 => None,
            1 => match self.sequence_ms() {
                Ok(duration) => duration,
                Err(()) => {
                    self.regs[STATUS] |= PROGRAM_ERROR;
                    return;
                }
            },
            _ => Some(10),
        };
        self.regs[GO] = 1;
        self.end = duration.map_or(NEVER, |ms| {
            self.tick.saturating_add((ms * hz).div_ceil(1000).max(1))
        });
    }

    fn write(&mut self, byte: u8, hz: u64) {
        if self.select {
            self.select = false;
            self.ptr = byte;
            return;
        }
        match self.ptr {
            0x02 => self.regs[MASK] = byte & 0x1f,
            0x07 => {
                if (self.regs[MODE] ^ byte) & 15 != 0 {
                    self.stop();
                }
                self.regs[MODE] = byte;
            }
            0x0c if byte & 1 != 0 => self.go(hz),
            0x0c => self.stop(),
            0x08..=0x0b | 0x0d..=0x1d | 0x1f..=0x2a | 0x2c | 0x2e..=0x30 => {
                self.regs[usize::from(self.ptr)] = byte
            }
            0xfd => self.addr = (u16::from(byte & 3) << 8) | (self.addr & 0xff),
            0xfe => self.addr = (self.addr & 0x300) | u16::from(byte),
            0xff => self.ram[usize::from(self.addr)] = byte,
            _ => {}
        }
        self.step();
    }

    fn vibrating(&self) -> bool {
        self.regs[GO] == 1 && self.regs[MODE] & 3 < 2
    }

    fn interrupting(&self) -> bool {
        self.regs[MODE] & 12 == 8 && self.regs[STATUS] & !self.regs[MASK] != 0
    }
}

struct Target {
    address: u8,
    hz: u64,
    state: Mutex<State>,
    tick: AtomicU64,
    end: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
    pins: Mutex<[Option<WireSource>; 2]>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{CLASS_NAME}@{:#x}", self.address)
    }
}

impl Target {
    fn sync(&self) {
        let lazy = self.lazy.lock().clone();
        if let Some(handle) = lazy {
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    fn drive(&self) {
        let levels = {
            let state = self.state.lock();
            [state.vibrating(), !state.interrupting()]
        };
        let pins = self.pins.lock().clone();
        for (pin, level) in pins.into_iter().zip(levels) {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(level));
            }
        }
    }

    fn update(&self, change: impl FnOnce(&mut State)) {
        let moved = {
            let mut state = self.state.lock();
            let end = state.end;
            change(&mut state);
            self.tick.store(state.tick, Ordering::Relaxed);
            self.end.store(state.end, Ordering::Relaxed);
            end != state.end
        };
        if moved {
            let lazy = self.lazy.lock().clone();
            if let Some(handle) = lazy {
                handle.event_moved();
            }
        }
        self.drive();
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        self.sync();
        self.state.lock().select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        self.sync();
        self.update(|s| s.write(byte, self.hz));
        Ack::Ack
    }

    fn read(&self) -> u8 {
        self.sync();
        // STATUS clears on read (SLOS893D §7.3.16.3). Sample and clear it
        // together so the ninth clock cannot erase a completion that arrived
        // while this byte was on the wire.
        let status = {
            let mut s = self.state.lock();
            if usize::from(s.ptr) != STATUS {
                return s.value(s.ptr);
            }
            ::core::mem::take(&mut s.regs[STATUS])
        };
        if status != 0 {
            self.drive();
        }
        status
    }

    fn read_ack(&self, _ack: Ack) {
        self.state.lock().step();
    }

    fn stop(&self) {
        self.state.lock().select = false;
    }

    fn peek(&self) -> u8 {
        let s = self.state.lock();
        s.value(s.ptr)
    }
}

/// The haptic driver and its bus connection.
#[derive(Debug)]
pub struct Drv2624 {
    target: Arc<Target>,
    bus: Option<Arc<I2cBus>>,
}

impl Drv2624 {
    /// Construct a haptic driver.
    ///
    /// # Errors
    ///
    /// Rejects missing or invalid properties and unknown bus names.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let hz = r.or_range("clock-hz", 1_000_000u64, 1..=u64::from(u32::MAX))?;
        let id = match r.or_enum("variant", "drv2624", &["drv2624", "drv2625"])? {
            "drv2625" => 0x13,
            _ => 0x03,
        };
        r.finish()?;
        Ok(Self::configured(
            Some(buses::attach(props, bus)?),
            address,
            hz,
            id,
        ))
    }

    fn configured(bus: Option<Arc<I2cBus>>, address: u8, hz: u64, id: u8) -> Self {
        Self {
            target: Arc::new(Target {
                address,
                hz,
                state: Mutex::with_rank(LockRank::DEVICE, State::new(id, 0)),
                tick: AtomicU64::new(0),
                end: AtomicU64::new(NEVER),
                lazy: Mutex::with_rank(LockRank::WIRE, None),
                pins: Mutex::with_rank(LockRank::WIRE, [None, None]),
            }),
            bus,
        }
    }

    /// A DRV2624 with a 1 MHz clock.
    #[must_use]
    pub fn with_bus(bus: Option<Arc<I2cBus>>, address: u8) -> Self {
        Self::configured(bus, address, 1_000_000, 0x03)
    }

    /// Bus interface for a host test.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        self.target.clone()
    }

    /// Inspect one register without consuming status or RAM data.
    #[must_use]
    pub fn register(&self, reg: u8) -> u8 {
        self.target.state.lock().value(reg)
    }

    /// Level of the playback indicator.
    #[must_use]
    pub fn vibrating(&self) -> bool {
        self.target.state.lock().vibrating()
    }
}

/// Device class shared by both variants.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "a TI DRV2624/5 I2C haptic driver with timed waveform playback",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "I2C bus name",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "seven-bit address (default 0x5a)",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "drv2624 (default) or drv2625",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "clock domain frequency (default 1 MHz)",
        },
    ],
    construct: |props| Ok(Box::new(Drv2624::new(props)?)),
};

impl Device for Drv2624 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        self.target.update(|s| {
            if kind == ResetKind::Cold {
                *s = State::new(s.regs[0], s.tick);
            } else {
                s.select = false;
            }
        });
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let index = match port {
            VIBRATING_PIN => 0,
            INT_PIN => 1,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: String::from("a DRV2624 drives `vibrating` and `int`"),
                });
            }
        };
        self.target.pins.lock()[index] = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.target.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.target.state.lock().clone();
        w.write_bytes(&s.regs)?;
        w.write_bytes(&s.ram)?;
        w.write_u16(s.addr)?;
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        w.write_u64(s.tick)?;
        w.write_u64(s.end)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let invalid = || Error::State(String::from("invalid DRV2624 state or variant"));
        let s = State {
            regs: r.read_bytes()?.try_into().map_err(|_| invalid())?,
            ram: r.read_bytes()?.try_into().map_err(|_| invalid())?,
            addr: r.read_u16()?,
            ptr: r.read_u8()?,
            select: r.read_bool()?,
            tick: r.read_u64()?,
            end: r.read_u64()?,
        };
        if s.regs[0] != self.register(0)
            || usize::from(s.addr) >= RAM_SIZE
            || s.regs[GO] > 1
            || (s.end != NEVER && (s.end <= s.tick || s.regs[GO] == 0))
        {
            return Err(invalid());
        }
        self.target.update(|state| *state = s);
        Ok(())
    }

    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.target.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        let done = {
            let mut state = self.target.state.lock();
            if tick <= state.tick {
                return;
            }
            state.tick = tick;
            self.target.tick.store(tick, Ordering::Relaxed);
            if state.end != NEVER && tick >= state.end {
                state.stop();
                state.regs[STATUS] |= DONE;
                self.target.end.store(NEVER, Ordering::Relaxed);
                true
            } else {
                false
            }
        };
        if done {
            self.target.drive();
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        let end = self.target.end.load(Ordering::Relaxed);
        (end != NEVER).then_some(end)
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        *self.target.lazy.lock() = Some(handle);
    }
}
impl Instance for Drv2624 {}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Drv2624::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> rsemu_core::machine::validate::ClassSchema {
    use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["drv2624", "drv2625"]))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(1, u64::from(u32::MAX)))
        .port(VIBRATING_PIN, PortDir::Out)
        .port(INT_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
