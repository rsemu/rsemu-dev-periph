//! ST wireless power receiver on I²C, at seven-bit address `0x61`.
//!
//! The board trace in rsemu/rsemu#250 names the part STWLC32. The public ST
//! register map matching its address, six monitor words, status byte and
//! command is the **STWLC38**, DS14078 Rev 1, §§8–9, Tables 6 and 10–16.
//! This model uses that map and its reset identity (chip 0x26, revision 3,
//! ROM 0x61) under the board name `st.stwlc32`. No patch or configuration
//! image is installed. The ENB and INTB polarities follow the pin description.
//!
//! A write starts with a 16-bit register pointer, high byte first. Reads
//! and writes advance one byte at a time. Multi-byte values are little
//! endian. A repeated START or STOP before a read preserves the pointer.
//!
//! * `0x0000..0x000e` gives the chip and firmware IDs and Qi receiver mode.
//! * `0x0080..0x008f` holds the interrupt enables, write-one-to-clear,
//!   latches and live status. Output on/off and rectifier-ready transitions
//!   latch independently of the enables. Any enabled latch pulls `int` low.
//! * `0x0090` turns VOUT on (bit 0) or off (bit 1). Both bits together do
//!   nothing and commands self-clear. No transmitter packets are sent.
//! * `0x0092..0x009d` reports VRECT, VOUT, output current, die temperature,
//!   operating frequency and the raw NTC reading, in that order.
//!
//! Board assumptions: the host supplies the I²C side even off the pad.
//! With `pad-present` low or `enb` high the receiver is idle and all six
//! measurements read zero. When a pad becomes available the rectifier is
//! ready immediately. VOUT starts on by default (`auto-enable`, Table 17).
//! Turning VOUT off leaves VRECT, temperature, frequency and NTC available.
//! The nominal readings are fixed properties, with no Qi negotiation, analog regulation,
//! protection faults, or nonvolatile programming. Unimplemented registers
//! read zero and ignore writes.

use ::core::fmt;
use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;

use rsemu_bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::Instance;
use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{LockRank, Mutex};
use rsemu_core::wire::{Level, WireId, WireSink, WireSource};

/// Machine-file class name.
pub const CLASS_NAME: &str = "st.stwlc32";
/// Seven-bit address (DS14078 §8).
pub const DEFAULT_ADDRESS: u8 = 0x61;
/// Board input, high when a charging pad is present.
pub const PAD_PIN: &str = "pad-present";
/// Chip enable, active low.
pub const ENB_PIN: &str = "enb";
/// Interrupt output, active low.
pub const INT_PIN: &str = "int";

const PAD_LINE: u32 = 0;
const ENB_LINE: u32 = 1;

// DS14078 Table 6. Chip, revision, customer, ROM, NVM patch, RAM patch,
// configuration, production ID and operation mode.
const ID: [u8; 15] = [0x26, 0, 3, 0, 0x61, 0, 0, 0, 0, 0, 0, 0, 7, 0, 2];

const ENABLE_MASK: u32 = 0x0077_1fef; // non-reserved bits, Table 12
const OUTPUT_ON: u16 = 1 << 6;
const OUTPUT_OFF: u16 = 1 << 7;
const VRECT_READY: u16 = 1 << 11;
const EVENTS: u16 = OUTPUT_ON | OUTPUT_OFF | VRECT_READY;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct State {
    ptr: u16,
    /// Remaining pointer bytes in a write. A partial address does not
    /// replace the pointer until the low byte arrives.
    remaining: u8,
    high: u8,
    pad: bool,
    enb: bool,
    output: bool,
    enabled: u32,
    latched: u16,
}

impl State {
    fn ready(&self) -> bool {
        self.pad && !self.enb
    }

    fn status(&self) -> u16 {
        if self.ready() {
            VRECT_READY | if self.output { OUTPUT_ON } else { OUTPUT_OFF }
        } else {
            0
        }
    }

    fn interrupting(&self) -> bool {
        self.latched & self.enabled as u16 != 0
    }

    fn set_output(&mut self, on: bool) {
        let output = on && self.ready();
        if output != self.output {
            self.output = output;
            self.latched |= if output { OUTPUT_ON } else { OUTPUT_OFF };
        }
    }

    fn inputs(&mut self, pad: bool, enb: bool, auto_enable: bool) {
        let was_ready = self.ready();
        self.pad = pad;
        self.enb = enb;
        if self.ready() != was_ready {
            if self.ready() {
                self.latched |= VRECT_READY;
            }
            self.set_output(auto_enable);
        }
    }

    fn write(&mut self, byte: u8) {
        match self.remaining {
            2 => {
                self.high = byte;
                self.remaining = 1;
                return;
            }
            1 => {
                self.ptr = u16::from_be_bytes([self.high, byte]);
                self.remaining = 0;
                return;
            }
            _ => {}
        }
        match self.ptr {
            0x80..=0x82 => {
                let mut mask = self.enabled.to_le_bytes();
                mask[usize::from(self.ptr - 0x80)] = byte;
                self.enabled = u32::from_le_bytes(mask) & ENABLE_MASK;
            }
            0x84..=0x85 => self.latched &= !(u16::from(byte) << ((self.ptr - 0x84) * 8)),
            0x90 => match byte & 3 {
                1 => self.set_output(true),
                2 => self.set_output(false),
                _ => {}
            },
            _ => {}
        }
        self.ptr = self.ptr.wrapping_add(1);
    }
}

struct Target {
    address: u8,
    readings: [u16; 6],
    auto_enable: bool,
    state: Mutex<State>,
    int: Mutex<Option<WireSource>>,
}

impl fmt::Debug for Target {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{CLASS_NAME}@{:#x}", self.address)
    }
}

impl Target {
    fn value(&self, state: &State, reg: u16) -> u8 {
        let index = usize::from(reg);
        match reg {
            0x00..=0x0e => ID[index],
            0x80..=0x83 => state.enabled.to_le_bytes()[index - 0x80],
            0x88..=0x89 => state.latched.to_le_bytes()[index - 0x88],
            0x8c..=0x8d => state.status().to_le_bytes()[index - 0x8c],
            0x94..=0x97 if !state.output => 0,
            0x92..=0x9d if state.ready() => {
                self.readings[(index - 0x92) / 2].to_le_bytes()[index & 1]
            }
            _ => 0,
        }
    }

    fn drive(&self) {
        let asserted = self.state.lock().interrupting();
        let source = self.int.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(!asserted));
        }
    }

    fn input(&self, line: u32, high: bool) {
        {
            let mut state = self.state.lock();
            let (pad, enb) = match line {
                PAD_LINE => (high, state.enb),
                ENB_LINE => (state.pad, high),
                _ => return,
            };
            state.inputs(pad, enb, self.auto_enable);
        }
        self.drive();
    }
}

impl WireSink for Target {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        self.input(line, level.is_high());
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        if address != Address::Seven(self.address) {
            return Ack::Nack;
        }
        self.state.lock().remaining = if dir == Direction::Write { 2 } else { 0 };
        Ack::Ack
    }

    fn write(&self, byte: u8) -> Ack {
        self.state.lock().write(byte);
        self.drive();
        Ack::Ack
    }

    fn read(&self) -> u8 {
        let state = self.state.lock();
        self.value(&state, state.ptr)
    }

    fn read_ack(&self, _ack: Ack) {
        let mut state = self.state.lock();
        state.ptr = state.ptr.wrapping_add(1);
    }

    fn stop(&self) {
        self.state.lock().remaining = 0;
    }

    fn peek(&self) -> u8 {
        self.read()
    }
}

/// A wireless power receiver with a board-controlled charging pad.
#[derive(Debug)]
pub struct Stwlc32 {
    target: Arc<Target>,
    bus: Arc<I2cBus>,
}

impl Stwlc32 {
    /// Build the receiver for a named bus.
    ///
    /// # Errors
    ///
    /// Returns an error for missing, unknown or invalid properties or a
    /// conflicting bus name.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let bus = r.require_str("bus")?;
        let address = r.or_range("address", u64::from(DEFAULT_ADDRESS), 0..=0x7f)? as u8;
        let pad = r.or(PAD_PIN, false)?;
        let auto_enable = r.or("auto-enable", true)?;
        let mut readings = [0; 6];
        for (value, (name, default, _)) in readings.iter_mut().zip(MONITORS) {
            *value = r.or_range(name, default, 0..=0xffff)? as u16;
        }
        r.finish()?;
        let mut state = State::default();
        state.inputs(pad, false, auto_enable);
        Ok(Self {
            target: Arc::new(Target {
                address,
                readings,
                auto_enable,
                state: Mutex::with_rank(LockRank::DEVICE, state),
                int: Mutex::with_rank(LockRank::LEAF, None),
            }),
            bus: buses::attach(props, bus)?,
        })
    }

    /// The bus-facing side.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        self.target.clone()
    }

    /// Change the presence of the charging pad, just as the board input does.
    pub fn set_pad_present(&self, present: bool) {
        self.target.input(PAD_LINE, present);
    }

    /// Read a register byte without changing the I²C pointer.
    #[must_use]
    pub fn register(&self, reg: u16) -> u8 {
        self.target.value(&self.target.state.lock(), reg)
    }

    /// Whether the active-low interrupt is asserted.
    #[must_use]
    pub fn interrupting(&self) -> bool {
        self.target.state.lock().interrupting()
    }
}

// DS14078 Table 10 register order. Defaults describe one nominal 5 V load.
const MONITORS: [(&str, u64, &str); 6] = [
    ("vrect-mv", 5500, "rectifier voltage in mV (default 5500)"),
    (
        "vout-mv",
        5000,
        "enabled output voltage in mV (default 5000)",
    ),
    ("iout-ma", 500, "enabled output current in mA (default 500)"),
    (
        "temperature-c",
        25,
        "die temperature in degrees C (default 25)",
    ),
    (
        "frequency-khz",
        150,
        "operating frequency in kHz (default 150)",
    ),
    ("ntc", 0, "raw NTC monitor word (default 0)"),
];

const fn monitor(index: usize) -> PropertySpec {
    PropertySpec {
        name: MONITORS[index].0,
        kind: ValueKind::Uint,
        required: false,
        summary: MONITORS[index].2,
    }
}

/// Device class for the receiver.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "ST wireless power receiver with a configurable charging pad and active-low INTB",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the named I2C bus",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "seven-bit I2C address (default 0x61)",
        },
        PropertySpec {
            name: PAD_PIN,
            kind: ValueKind::Bool,
            required: false,
            summary: "initial charging pad presence (default false)",
        },
        PropertySpec {
            name: "auto-enable",
            kind: ValueKind::Bool,
            required: false,
            summary: "enable VOUT automatically on pad arrival (default true)",
        },
        monitor(0),
        monitor(1),
        monitor(2),
        monitor(3),
        monitor(4),
        monitor(5),
    ],
    construct: |props| Ok(Box::new(Stwlc32::new(props)?)),
};

impl Device for Stwlc32 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        self.bus.attach(self.slave())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut state = self.target.state.lock();
            if kind == ResetKind::Cold {
                // The board still controls the pad and ENB.
                let (pad, enb) = (state.pad, state.enb);
                *state = State::default();
                state.inputs(pad, enb, self.target.auto_enable);
            } else {
                state.remaining = 0;
            }
        }
        self.target.drive();
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            PAD_PIN => PAD_LINE,
            ENB_PIN => ENB_LINE,
            _ => return None,
        };
        Some(SinkPin {
            sink: self.target.clone(),
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != INT_PIN {
            return Err(Error::Config {
                at: port.to_string(),
                message: String::from("the receiver drives only `int`"),
            });
        }
        *self.target.int.lock() = Some(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.target.drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = self.target.state.lock().clone();
        w.write_u16(state.ptr)?;
        w.write_u8(state.remaining)?;
        // Only a partly received pointer needs the buffered byte.
        w.write_u8(if state.remaining == 1 { state.high } else { 0 })?;
        w.write_bool(state.pad)?;
        w.write_bool(state.enb)?;
        w.write_bool(state.output)?;
        w.write_u32(state.enabled)?;
        w.write_u16(state.latched)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State {
            ptr: r.read_u16()?,
            remaining: r.read_u8()?.min(2),
            high: r.read_u8()?,
            pad: r.read_bool()?,
            enb: r.read_bool()?,
            output: r.read_bool()?,
            enabled: r.read_u32()? & ENABLE_MASK,
            latched: r.read_u16()? & EVENTS,
        };
        state.output &= state.ready();
        *self.target.state.lock() = state;
        self.target.drive();
        Ok(())
    }
}

impl Instance for Stwlc32 {}

/// Add the receiver to a registry.
///
/// # Errors
///
/// Returns an error on a duplicate class name.
pub fn register(registry: &mut rsemu_core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind the receiver into the machine graph.
///
/// # Errors
///
/// Returns an error on a duplicate binding.
pub fn bind(bindings: &mut rsemu_core::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Stwlc32::new(props)?)))
}

/// The receiver's machine-file properties and pins.
#[must_use]
pub fn schema() -> ClassSchema {
    let mut schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str).required())
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new(PAD_PIN, ValueKind::Bool))
        .prop(PropSchema::new("auto-enable", ValueKind::Bool));
    for (name, _, _) in MONITORS {
        schema = schema.prop(PropSchema::new(name, ValueKind::Uint).range(0, 0xffff));
    }
    schema
        .port(PAD_PIN, PortDir::In)
        .port(ENB_PIN, PortDir::In)
        .port(INT_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
