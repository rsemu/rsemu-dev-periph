//! TI BQ27520-G4 single-cell fuel gauge, I²C address 0x55.
//!
//! ```text
//! osc tick = 1000 Hz
//! object gauge "ti.bq27520-g4" {
//!   bus = "i2c2", capacity = 1200, charge = 75
//!   voltage = 3950, current = -120, temperature = 25
//!   clock = tick, clock-hz = 1000
//! }
//! wire gauge.soc-int -> gpioe.in10 { pull = "up" }
//! wire gauge.bat-low -> gpioe.in9
//! ```
//!
//! Without `clock-hz` the battery is fixed. With a matching clock domain
//! the gauge integrates the signed current in mA once per second. Negative
//! current discharges. Voltage and temperature remain fixed. `soc-int` is
//! active low for 1 ms (rounded up to a tick) when the reported percentage
//! changes. `bat-low` is active high at the SOC1 threshold of 150 mAh and
//! clears above 175 mAh. Both polarities follow the default Op Config.
//!
//! The model starts with an initialized, present cell. Nominal, compensated,
//! filtered and unfiltered capacities coincide. It does no cell learning,
//! resistance scaling, temperature compensation or charge termination.
//! Internal and external temperatures agree. The default sensor configuration
//! ignores temperature writes. Low voltage and temperature flags describe
//! steady conditions. Unsupported commands read zero.
//!
//! Data flash is storage. Select a subclass and block at 0x3e and 0x3f,
//! edit the 32-byte window at 0x40 and commit with its checksum at 0x60.
//! Stored changes survive a reset and do not reconfigure the battery or
//! outputs. No access modes or programming delays are simulated.
//!
//! Sources: Texas Instruments, *bq27520-G4 Technical Reference Manual*,
//! [SLUUA35](https://www.ti.com/lit/ug/sluua35/sluua35.pdf), Tables 2-1,
//! 2-2, 2-3, 2-5, 3-1, 4-3, 5-4, 5-10 and §§2.1–2.27, 4.6, 5.3.4.
//! The [SLUSB20C data sheet](https://www.ti.com/lit/ds/symlink/bq27520-g4.pdf)
//! gives the pins, I²C address and SOC1 hysteresis.

use ::core::fmt;
use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::sync::Arc;

use rsemu_bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::Instance;
use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Drive, Level, NetMode, WireSource};

/// The machine file class name.
pub const CLASS_NAME: &str = "ti.bq27520-g4";
/// The seven-bit form of the gauge's 0xaa/0xab write/read addresses.
pub const DEFAULT_ADDRESS: u8 = 0x55;
const STATE_VERSION: u32 = 1;
const NO_EVENT: u64 = u64::MAX;
const OP_CONFIG: u16 = 0x0973;
const STANDBY: i16 = -10;
const SOC1_SET: u16 = 150;
const SOC1_CLEAR: u16 = 175;
const SYSDOWN_MV: u16 = 3150;

#[derive(Debug, Clone, Copy)]
struct Battery {
    voltage: u16,
    charge: u8,
    capacity: u16,
    celsius: i8,
    current: i16,
    cycles: u16,
}

impl Battery {
    fn full_mas(self) -> u32 {
        u32::from(self.capacity) * 3600
    }

    fn temperature(self) -> u16 {
        // Decikelvin, with the half-unit rounded up.
        (2732 + 10 * i16::from(self.celsius)) as u16
    }
}

/// Data flash uses big-endian fields inside blocks, unlike command words.
#[derive(Debug, Default)]
struct Flash {
    class: u8,
    page: u8,
    control: u8,
    window: [u8; 32],
    blocks: BTreeMap<(u8, u8), [u8; 32]>,
}

impl Flash {
    fn new(b: Battery) -> Flash {
        // Defaults for the ordinary battery parameters in Table 4-3.
        let mut f = Flash::default();
        let data = f.blocks.entry((48, 0)).or_default();
        data[4] = STANDBY as u8;
        data[10..12].copy_from_slice(&b.capacity.to_be_bytes());
        let discharge = f.blocks.entry((49, 0)).or_default();
        discharge[..2].copy_from_slice(&SOC1_SET.to_be_bytes());
        discharge[2..4].copy_from_slice(&SOC1_CLEAR.to_be_bytes());
        discharge[9..11].copy_from_slice(&SYSDOWN_MV.to_be_bytes());
        let registers = f.blocks.entry((64, 0)).or_default();
        registers[..2].copy_from_slice(&OP_CONFIG.to_be_bytes());
        registers[7] = 1; // SOC Delta
        registers[11..15].copy_from_slice(&[0x4a, 0x2c, 0x5e, 0]);
        f
    }

    fn select(&mut self, class: u8, page: u8) {
        self.class = class;
        self.page = page;
        self.window = self.blocks.get(&(class, page)).copied().unwrap_or_default();
    }

    fn checksum(&self) -> u8 {
        !self.window.iter().copied().fold(0u8, u8::wrapping_add)
    }

    fn read(&self, reg: u8) -> u8 {
        match reg {
            0x3e => self.class,
            0x3f => self.page,
            0x40..=0x5f => self.window[usize::from(reg - 0x40)],
            0x60 => self.checksum(),
            0x61 => self.control,
            _ => 0,
        }
    }

    fn write(&mut self, reg: u8, byte: u8) {
        match reg {
            0x3e => self.select(byte, self.page),
            0x3f => self.select(self.class, byte),
            0x40..=0x5f => self.window[usize::from(reg - 0x40)] = byte,
            0x60 if byte == self.checksum() => {
                self.blocks.insert((self.class, self.page), self.window);
            }
            0x61 => self.control = byte,
            _ => {}
        }
    }
}

#[derive(Debug)]
struct State {
    ptr: u8,
    select: bool,
    control_lo: u8,
    reply: u16,
    mode: u16,
    rate: i16,
    remaining_mas: u32,
    low: bool,
    flash: Flash,
    ticks: u64,
    pulse_end: u64,
}

impl State {
    fn new(b: Battery) -> State {
        let remaining_mas = b.full_mas() / 100 * u32::from(b.charge);
        State {
            ptr: 0,
            select: false,
            control_lo: 0,
            reply: Self::INITIALIZED,
            mode: 0,
            rate: 0,
            remaining_mas,
            low: remaining_mas <= u32::from(SOC1_SET) * 3600,
            flash: Flash::new(b),
            ticks: 0,
            pulse_end: 0,
        }
    }

    // Table 2-3: INITCOMP, VOK and QEN.
    const INITIALIZED: u16 = 0x0083;

    fn control(&mut self, command: u16) {
        self.reply = match command {
            0x0000 => Self::INITIALIZED | self.mode,
            0x0001 => 0x0520,
            0x0002 => 0x0329,
            // Hibernate and snooze requests are reflected in the status.
            0x0011..=0x0014 => {
                let mask = if command <= 0x12 { 1 << 6 } else { 1 << 5 };
                if command & 1 != 0 {
                    self.mode |= mask;
                } else {
                    self.mode &= !mask;
                }
                0
            }
            _ => 0,
        }
    }

    fn soc(&self, b: Battery) -> u16 {
        (u64::from(self.remaining_mas) * 100).div_ceil(u64::from(b.full_mas())) as u16
    }

    fn time_to_empty(&self, rate: i16) -> u16 {
        if rate >= 0 {
            return u16::MAX;
        }
        let minutes = self.remaining_mas / (u32::from(rate.unsigned_abs()) * 60);
        minutes.min(u32::from(u16::MAX - 1)) as u16
    }

    fn flags(&self, b: Battery) -> u16 {
        let mut flags = (1 << 5) | (1 << 3); // OCV_GD and BAT_DET
        if self.low {
            flags |= 1 << 2;
        }
        if b.voltage < SYSDOWN_MV {
            flags |= 1 << 1;
        }
        if b.current < 0 {
            flags |= 1;
        }
        if self.remaining_mas == b.full_mas() {
            flags |= 1 << 9; // FC
        } else if (0..=45).contains(&b.celsius) {
            flags |= 1 << 8; // CHG
        } else {
            flags |= 1 << 11; // CHG_INH
        }
        flags
    }

    fn read(&self, reg: u8, b: Battery) -> u8 {
        let word = match reg & !1 {
            0x00 => self.reply,
            0x02 => self.rate as u16,
            0x04 => self.time_to_empty(self.rate),
            0x06 | 0x28 => b.temperature(),
            0x08 => b.voltage,
            0x0a => self.flags(b),
            0x0c | 0x10 | 0x6c | 0x6e => ((self.remaining_mas + 1800) / 3600) as u16,
            0x0e | 0x12 | 0x2e | 0x70 | 0x72 => b.capacity,
            0x14 | 0x22 => b.current as u16,
            0x16 => self.time_to_empty(b.current),
            0x18 => STANDBY as u16,
            0x1a => self.time_to_empty(STANDBY),
            0x1c => 0x0264, // Initial SOH, 100 percent
            0x1e => b.cycles,
            0x20 | 0x74 => self.soc(b),
            0x2a => 0, // No fast resistance scaling.
            0x2c => OP_CONFIG,
            _ => return self.flash.read(reg),
        };
        word.to_le_bytes()[usize::from(reg & 1)]
    }

    fn write(&mut self, byte: u8) {
        if self.select {
            self.ptr = byte;
            self.select = false;
            return;
        }
        match self.ptr {
            0 => self.control_lo = byte,
            1 => self.control(u16::from_le_bytes([self.control_lo, byte])),
            2 | 3 => {
                let mut bytes = self.rate.to_le_bytes();
                bytes[usize::from(self.ptr & 1)] = byte;
                self.rate = i16::from_le_bytes(bytes);
            }
            _ => self.flash.write(self.ptr, byte),
        }
        self.ptr = self.ptr.wrapping_add(1);
    }

    fn next(&self, b: Battery, hz: u64) -> u64 {
        if self.pulse_end != 0 {
            self.pulse_end
        } else if hz == 0
            || b.current == 0
            || (b.current < 0 && self.remaining_mas == 0)
            || (b.current > 0 && self.remaining_mas == b.full_mas())
        {
            NO_EVENT
        } else {
            self.ticks.saturating_add(hz - self.ticks % hz)
        }
    }

    fn step(&mut self, b: Battery, hz: u64) {
        if self.pulse_end != 0 {
            self.pulse_end = 0;
            return;
        }
        let old = self.soc(b);
        self.remaining_mas = self
            .remaining_mas
            .saturating_add_signed(i32::from(b.current))
            .min(b.full_mas());
        if self.remaining_mas <= u32::from(SOC1_SET) * 3600 {
            self.low = true;
        } else if self.remaining_mas > u32::from(SOC1_CLEAR) * 3600 {
            self.low = false;
        }
        if self.soc(b) != old {
            self.pulse_end = self.ticks.saturating_add(hz.div_ceil(1000));
        }
    }
}

struct Target {
    address: u8,
    battery: Battery,
    state: Mutex<State>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{CLASS_NAME}@{:#x}", self.address)
    }
}

impl I2cSlave for Target {
    fn address(&self, addr: Address, dir: Direction) -> Ack {
        if addr != Address::Seven(self.address) {
            return Ack::Nack;
        }
        self.state.lock().select = dir == Direction::Write;
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        self.state.lock().write(byte);
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let s = self.state.lock();
        s.read(s.ptr, self.battery)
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

/// A BQ27520-G4 and its I²C attachment.
#[derive(Debug)]
pub struct Bq27520 {
    target: Arc<Target>,
    bus: Arc<I2cBus>,
    hz: u64,
    ticks: AtomicU64,
    next: AtomicU64,
    soc_int: Mutex<Option<WireSource>>,
    bat_low: Mutex<Option<WireSource>>,
}

impl Bq27520 {
    /// Build a gauge from a bus name and optional cell measurements.
    ///
    /// # Errors
    ///
    /// A missing bus, an invalid property or a conflicting bus name.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let battery = Battery {
            voltage: r.or_range("voltage", 3950u64, 0..=6000)? as u16,
            charge: r.or_range("charge", 75u64, 0..=100)? as u8,
            capacity: r.or_range("capacity", 1000u64, 1..=65535)? as u16,
            celsius: r.or_range("temperature", 25i64, -128..=127)? as i8,
            current: r.or_range("current", 0i64, -32768..=32767)? as i16,
            cycles: r.or_range("cycles", 0u64, 0..=65535)? as u16,
        };
        let hz = r.optional::<u64>("clock-hz")?.unwrap_or(0);
        if hz != 0 && !(1000..=u64::from(u32::MAX)).contains(&hz) {
            return Err(Error::Property(String::from(
                "clock-hz must be zero or 1000..=4294967295 for a 1 ms pulse",
            )));
        }
        r.finish()?;
        let state = State::new(battery);
        let next = state.next(battery, hz);
        Ok(Bq27520 {
            target: Arc::new(Target {
                address,
                battery,
                state: Mutex::with_rank(LockRank::DEVICE, state),
            }),
            bus: buses::attach(props, bus)?,
            hz,
            ticks: AtomicU64::new(0),
            next: AtomicU64::new(next),
            soc_int: Mutex::with_rank(LockRank::WIRE, None),
            bat_low: Mutex::with_rank(LockRank::WIRE, None),
        })
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.target) as Arc<dyn I2cSlave>
    }

    fn publish(&self, s: &State) {
        self.ticks.store(s.ticks, Ordering::Relaxed);
        self.next
            .store(s.next(self.target.battery, self.hz), Ordering::Relaxed);
    }

    fn drive(&self) {
        let (pulse, low) = {
            let s = self.target.state.lock();
            (s.pulse_end != 0, s.low)
        };
        let irq = self.soc_int.lock().clone();
        if let Some(irq) = irq {
            let level = Level::from_bool(!pulse);
            // Open drain on a resolved net. Legacy level-only connections
            // assume a pull-up on the board.
            match irq.wire().mode() {
                NetMode::Resolved(_) => irq.drive(Drive::open_drain(level)),
                NetMode::PerSink => irq.set(level),
            };
        }
        let pin = self.bat_low.lock().clone();
        if let Some(pin) = pin {
            pin.set(Level::from_bool(low));
        }
    }
}

/// The gauge's device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "TI BQ27520-G4 I2C fuel gauge with SOC_INT and BAT_LOW",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the I2C bus name",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "seven-bit address (default 0x55)",
        },
        PropertySpec {
            name: "voltage",
            kind: ValueKind::Uint,
            required: false,
            summary: "cell voltage in mV (default 3950)",
        },
        PropertySpec {
            name: "charge",
            kind: ValueKind::Uint,
            required: false,
            summary: "initial charge in percent (default 75)",
        },
        PropertySpec {
            name: "capacity",
            kind: ValueKind::Uint,
            required: false,
            summary: "full and design capacity in mAh (default 1000)",
        },
        PropertySpec {
            name: "temperature",
            kind: ValueKind::Int,
            required: false,
            summary: "temperature in degrees Celsius (default 25)",
        },
        PropertySpec {
            name: "current",
            kind: ValueKind::Int,
            required: false,
            summary: "current in mA, negative for discharge (default zero)",
        },
        PropertySpec {
            name: "cycles",
            kind: ValueKind::Uint,
            required: false,
            summary: "reported cycle count (default zero)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "clock rate for current integration, at least 1000 Hz (default zero for fixed charge)",
        },
    ],
    construct: |props| Ok(Box::new(Bq27520::new(props)?)),
};

impl Device for Bq27520 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.bus.attach(self.slave())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut s = self.target.state.lock();
            if kind == ResetKind::Cold {
                let blocks = ::core::mem::take(&mut s.flash.blocks);
                *s = State::new(self.target.battery);
                s.flash.blocks = blocks;
                s.flash.select(0, 0);
            }
            s.select = false;
            self.publish(&s);
        }
        self.drive();
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            "soc-int" => *self.soc_int.lock() = Some(source),
            "bat-low" => *self.bat_low.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: String::from("the gauge drives soc-int and bat-low"),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.drive();
    }

    fn is_lazy(&self) -> bool {
        self.hz != 0
    }

    fn current_tick(&self) -> u64 {
        self.ticks.load(Ordering::Relaxed)
    }

    fn next_event_tick(&self) -> Option<u64> {
        let tick = self.next.load(Ordering::Relaxed);
        (tick != NO_EVENT).then_some(tick)
    }

    fn advance_to(&self, tick: u64) {
        let battery = self.target.battery;
        loop {
            {
                let mut s = self.target.state.lock();
                if tick <= s.ticks {
                    return;
                }
                let next = s.next(battery, self.hz);
                if next > tick || next == NO_EVENT {
                    s.ticks = tick;
                    self.publish(&s);
                    return;
                }
                s.ticks = next;
                s.step(battery, self.hz);
                self.publish(&s);
            }
            self.drive();
        }
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.target.state.lock();
        w.write_u8(s.ptr)?;
        w.write_bool(s.select)?;
        w.write_u8(s.control_lo)?;
        w.write_u16(s.reply)?;
        w.write_u16(s.mode)?;
        w.write_u16(s.rate as u16)?;
        w.write_u32(s.remaining_mas)?;
        w.write_bool(s.low)?;
        w.write_u64(s.ticks)?;
        w.write_u64(s.pulse_end)?;
        w.write_u8(s.flash.class)?;
        w.write_u8(s.flash.page)?;
        w.write_u8(s.flash.control)?;
        w.write_all(&s.flash.window)?;
        w.write_u32(s.flash.blocks.len() as u32)?;
        for (&(class, page), bytes) in &s.flash.blocks {
            w.write_u8(class)?;
            w.write_u8(page)?;
            w.write_all(bytes)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::new(self.target.battery);
        s.ptr = r.read_u8()?;
        s.select = r.read_bool()?;
        s.control_lo = r.read_u8()?;
        s.reply = r.read_u16()?;
        s.mode = r.read_u16()?;
        s.rate = r.read_u16()? as i16;
        s.remaining_mas = r.read_u32()?;
        s.low = r.read_bool()?;
        s.ticks = r.read_u64()?;
        s.pulse_end = r.read_u64()?;
        if s.remaining_mas > self.target.battery.full_mas()
            || s.mode & !0x60 != 0
            || (s.pulse_end != 0
                && (s.pulse_end <= s.ticks || s.pulse_end - s.ticks > self.hz.div_ceil(1000)))
        {
            return Err(Error::State(String::from(
                "invalid BQ27520-G4 measurement state",
            )));
        }
        s.flash.class = r.read_u8()?;
        s.flash.page = r.read_u8()?;
        s.flash.control = r.read_u8()?;
        s.flash.window.copy_from_slice(r.take(32)?);
        s.flash.blocks.clear();
        let count = r.read_u32()?;
        if count > 65536 {
            return Err(Error::State(String::from("too many BQ27520-G4 blocks")));
        }
        for _ in 0..count {
            let key = (r.read_u8()?, r.read_u8()?);
            let mut bytes = [0; 32];
            bytes.copy_from_slice(r.take(32)?);
            if s.flash.blocks.insert(key, bytes).is_some() {
                return Err(Error::State(String::from("duplicate BQ27520-G4 block")));
            }
        }
        {
            let mut state = self.target.state.lock();
            *state = s;
            self.publish(&state);
        }
        Ok(())
    }

    fn after_load(&self) {
        self.drive();
    }
}

impl Instance for Bq27520 {}

/// Add the gauge to a registry.
///
/// # Errors
///
/// Its class name is already in use.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind the class into the machine graph.
///
/// # Errors
///
/// Its class is already bound.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Bq27520::new(props)?)))
}

/// The validator schema for the gauge.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("voltage", ValueKind::Uint).range(0, 6000))
        .prop(PropSchema::new("charge", ValueKind::Uint).range(0, 100))
        .prop(PropSchema::new("capacity", ValueKind::Uint).range(1, 65535))
        .prop(PropSchema::new("temperature", ValueKind::Int))
        .prop(PropSchema::new("current", ValueKind::Int))
        .prop(PropSchema::new("cycles", ValueKind::Uint).range(0, 65535))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .port("soc-int", PortDir::Out)
        .port("bat-low", PortDir::Out)
}

#[cfg(test)]
mod tests;
