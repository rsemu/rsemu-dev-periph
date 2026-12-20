//! XPT2046 four-wire resistive touch controller.
//!
//! Wire `cs` (active low), `sck`, `mosi`, `miso` to a mode-0 SPI master
//! or GPIOs. Alternatively set `bus` and the `cs` index. A control byte
//! followed by two zero bytes returns one null bit, the 12-bit ADC value
//! and three padding bits. The next command can overlap the low byte.
//! The active-low `penirq` output follows contact when PD0 is clear.
//!
//! The host port accepts display pixels and 12-bit pressure. The X and Y
//! calibration endpoints are raw ADC values at opposite edges of the glass.
//! Swapping the axes precedes calibration. Descending endpoints mirror an axis.
//! Single-ended and differential panel measurements assume ideal, equal
//! reference spans. PD1 controls the internal reference, which settles
//! instantly here. Single-ended AUX, VBAT and temperature inputs take fixed
//! ADC codes. No analog noise, driver resistance or BUSY pin is modeled.
//! The named bus advances a byte at a time. Wired clocks advance one bit.
//!
//! See the Shenzhen XPTEK [XPT2046 Touch Screen Controller](https://files.waveshare.com/upload/9/98/XPT2046-EN.pdf),
//! input selection tables on p. 15, touch pressure on p. 20, Tables 6–8
//! and Figures 12–14 (serial interface and PENIRQ).

use alloc::boxed::Box;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use rsemu_bus::spi::{
    ChipSelect, Format, MAX_CHIP_SELECTS, SlavePins, SpiBus, SpiSlave, buses, pin,
};
use rsemu_core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use rsemu_core::error::{Error, Result};
use rsemu_core::machine::realize::Instance;
use rsemu_core::props::{Props, ValueKind};
use rsemu_core::state::{ChunkReader, ChunkWriter, Sink, Source};
use rsemu_core::sync::{AtomicBool, LockRank, Mutex, Ordering};
use rsemu_core::wire::{Level, WireId, WireSink, WireSource};

/// Registry name.
pub const CLASS_NAME: &str = "xpt.xpt2046";
/// Active-low pen interrupt.
pub const PENIRQ_PIN: &str = "penirq";
/// The host port used when `touch` is omitted.
pub const DEFAULT_TOUCH_PORT: &str = "touch";

const MAX_CS: u64 = MAX_CHIP_SELECTS as u64 - 1;
const FULL: u16 = 4095;
const START: u8 = 0x80;
const MODE_8: u8 = 8;
const SINGLE_ENDED: u8 = 4;
const PD0: u8 = 1;

#[derive(Debug, Clone, Copy)]
struct Axis {
    span: u16,
    first: u16,
    last: u16,
}

impl Axis {
    fn adc(self, pixel: u16) -> u16 {
        let span = u32::from(self.span - 1);
        let n = u32::from(pixel).min(span);
        ((u32::from(self.first) * (span - n) + u32::from(self.last) * n + span / 2) / span) as u16
    }
}

#[derive(Debug, Clone, Copy)]
struct Calibration {
    x: Axis,
    y: Axis,
    swap: bool,
    pressure: u16,
    temp0: u16,
    temp1: u16,
    vbat: u16,
    aux: u16,
}

#[derive(Debug, Default, Clone, Copy)]
struct State {
    x: u16,
    y: u16,
    pressure: u16,
    // Control byte in progress including its leading one.
    incoming: u8,
    // The last completed control byte retains both power bits across CS.
    control: u8,
    reply: u16,
    remaining: u8,
    measuring: bool,
}

impl State {
    fn channel(&self) -> u8 {
        (self.control >> 4) & 7
    }

    fn irq(&self) -> Level {
        let low = if self.measuring {
            matches!(self.channel(), 1 | 3 | 4 | 5)
        } else {
            self.control & PD0 == 0 && self.pressure != 0
        };
        Level::from_bool(!low)
    }

    fn sample(&self, cfg: Calibration) -> u16 {
        let (x, y) = if cfg.swap {
            (self.y, self.x)
        } else {
            (self.x, self.y)
        };
        match self.channel() {
            1 if self.pressure != 0 => cfg.y.adc(y),
            5 if self.pressure != 0 => cfg.x.adc(x),
            // Choose a symmetric pair of codes that satisfies the CYD's
            // pressure estimate 4095 + Z1 - Z2, including an open panel.
            3 => self.pressure.div_ceil(2),
            4 => FULL - self.pressure / 2,
            _ if self.control & SINGLE_ENDED == 0 => 0,
            0 => cfg.temp0,
            2 => cfg.vbat,
            6 => cfg.aux,
            7 => cfg.temp1,
            _ => 0,
        }
    }

    fn exchange(&mut self, cfg: Calibration, byte: u8, bits: u8) -> u32 {
        let mut outgoing = 0;
        for bit in (0..bits).rev() {
            outgoing = (outgoing << 1) | u32::from(self.reply >> 15);
            self.reply <<= 1;
            // A new start is accepted from clock 15 (11 in 8-bit mode),
            // even when it falls in the middle of a byte (Table 7).
            let ready = self.remaining <= 7;
            self.remaining = self.remaining.saturating_sub(1);
            if ready {
                self.incoming = (self.incoming << 1) | ((byte >> bit) & 1);
                if self.incoming & START != 0 {
                    self.control = ::core::mem::take(&mut self.incoming);
                    let code = self.sample(cfg);
                    self.reply = code << 3;
                    self.remaining = 13;
                    if self.control & MODE_8 != 0 {
                        self.reply &= 0x7f80;
                        self.remaining = 9;
                    }
                }
            }
        }
        outgoing
    }

    // PENIRQ returns to its PD0-selected state on the falling edge
    // following bit 1 of the ADC result (p. 25). The LSB is still due.
    fn falling_edge(&mut self) {
        self.measuring = self.remaining > 1;
    }

    fn end_frame(&mut self) {
        self.measuring = false;
        self.incoming = 0;
        self.reply = 0;
        self.remaining = 0;
    }
}

/// The host end of a single-contact panel, shared with the SPI interface.
#[derive(Debug)]
pub struct Panel {
    state: Mutex<State>,
    pressure: Mutex<u16>,
    irq: Mutex<Option<WireSource>>,
}

impl Panel {
    fn new() -> Self {
        Self {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            pressure: Mutex::with_rank(LockRank::DEVICE, 2048),
            irq: Mutex::with_rank(LockRank::WIRE, None),
        }
    }

    /// Place a contact in display pixels. Zero pressure lifts the pen.
    pub fn set(&self, x: u16, y: u16, pressure: u16) {
        {
            let mut s = self.state.lock();
            (s.x, s.y) = if pressure == 0 { (0, 0) } else { (x, y) };
            s.pressure = pressure.min(FULL);
        }
        self.drive();
    }

    /// Touch at the pressure configured for pointer input.
    pub fn press(&self, x: u16, y: u16) {
        let pressure = *self.pressure.lock();
        self.set(x, y, pressure);
    }

    /// Lift the pen.
    pub fn release(&self) {
        self.set(0, 0, 0);
    }

    /// The current display coordinates and pressure, if touching.
    #[must_use]
    pub fn contact(&self) -> Option<(u16, u16, u16)> {
        let s = self.state.lock();
        (s.pressure != 0).then_some((s.x, s.y, s.pressure))
    }

    fn drive(&self) {
        let irq = self.irq.lock().clone();
        if let Some(irq) = irq {
            let level = self.state.lock().irq();
            irq.set(level);
        }
    }
}

/// Named touch ports and pressure-aware record/replay.
pub mod touch {
    use super::Panel;
    use alloc::string::String;
    use alloc::sync::Arc;
    use alloc::vec::Vec;

    use rsemu_core::error::Result;
    use rsemu_core::hosts::{HostKind, HostObjects};
    use rsemu_core::props::Props;
    use rsemu_core::record::{Channel, FnSink, InputSink};

    /// The kind a touch port is filed under in a build's [`HostObjects`].
    pub const KIND: HostKind = HostKind::door("xpt2046-touch", make_sink);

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

    /// Find the device end of the port, or create a private panel for
    /// properties outside a build.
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

    /// Display X, display Y and pressure as little-endian 16-bit values.
    /// A zero pressure records a lift.
    pub const RECORD_BYTES: usize = 6;

    /// One movement encoded for [`channel`].
    #[must_use]
    pub fn movement(x: u16, y: u16, pressure: u16) -> [u8; RECORD_BYTES] {
        let [x0, x1] = x.to_le_bytes();
        let [y0, y1] = y.to_le_bytes();
        let [p0, p1] = pressure.to_le_bytes();
        [x0, x1, y0, y1, p0, p1]
    }

    /// Record/replay channel `xpt2046-touch:<name>`.
    #[must_use]
    pub fn channel(name: &str) -> Channel {
        Channel::new(KIND, name)
    }

    /// The [`InputSink`] that applies a recorded payload to `panel`.
    ///
    /// Rewinding restores the contact from the machine snapshot.
    #[must_use]
    pub fn sink(panel: &Arc<Panel>) -> Arc<dyn InputSink> {
        let panel = Arc::clone(panel);
        Arc::new(FnSink::new("xpt2046-touch", move |payload: &[u8]| {
            let (movements, _partial) = payload.as_chunks::<RECORD_BYTES>();
            for &[x0, x1, y0, y1, p0, p1] in movements {
                panel.set(
                    u16::from_le_bytes([x0, x1]),
                    u16::from_le_bytes([y0, y1]),
                    u16::from_le_bytes([p0, p1]),
                );
            }
        }))
    }

    /// [`sink`], reached through the erased handle the host-object table
    /// holds, so a sealed table can wire a panel without being told.
    fn make_sink(object: &Arc<dyn ::core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
        Some(sink(&Arc::clone(object).downcast::<Panel>().ok()?))
    }
}

#[derive(Debug)]
struct Adc {
    panel: Arc<Panel>,
    cfg: Calibration,
    wired: bool,
}

impl SpiSlave for Adc {
    fn format(&self) -> Format {
        // A wired master can start the next command on any clock. Give
        // SlavePins one bit at a time so even unaligned replies are ready
        // on the very next edge.
        if self.wired {
            Format {
                bits: 1,
                ..Format::DEFAULT
            }
        } else {
            Format::DEFAULT
        }
    }

    fn select(&self, _selected: bool) {
        self.panel.state.lock().end_frame();
        self.panel.drive();
    }

    fn transfer(&self, mosi: u32) -> u32 {
        let mut s = self.panel.state.lock();
        let answer = s.exchange(self.cfg, mosi as u8, self.format().bits);
        // SlavePins holds the bus lock until after transfer and peek.
        // Its caller publishes the interrupt on the falling edge.
        if !self.wired {
            s.falling_edge();
            drop(s);
            self.panel.drive();
        }
        answer
    }

    fn peek(&self) -> u32 {
        u32::from(self.panel.state.lock().reply >> (16 - self.format().bits))
    }
}

#[derive(Debug)]
struct Pads {
    pins: SlavePins,
    panel: Arc<Panel>,
    miso: Mutex<Option<WireSource>>,
    held: AtomicBool,
}

impl Pads {
    fn drive_miso(&self) {
        let source = self.miso.lock().clone();
        if let Some(source) = source {
            source.set(Level::from_bool(self.held.load(Ordering::Relaxed)));
        }
    }

    fn latch(&self) {
        self.held
            .store(self.pins.miso_level().is_high(), Ordering::Relaxed);
        self.drive_miso();
    }
}

impl WireSink for Pads {
    fn set_level(&self, _src: WireId, line: u32, level: Level) {
        self.pins.drive(line, level);
        // Mode 0 samples MOSI on the rising edge. SlavePins advances its
        // register immediately then, but DOUT must hold the bit through
        // SCK high for firmware doing digitalWrite(HIGH), digitalRead().
        if line == pin::CS {
            self.latch();
        } else if line == pin::SCK && level.is_low() {
            self.panel.state.lock().falling_edge();
            self.latch();
            self.panel.drive();
        }
    }
}

/// An XPT2046 connected by GPIOs or an optional named SPI bus.
#[derive(Debug)]
pub struct Xpt2046 {
    pads: Arc<Pads>,
    bus: Option<Arc<SpiBus>>,
    cs: ChipSelect,
    cfg: Calibration,
}

impl Xpt2046 {
    /// Construct the device and find its host port.
    ///
    /// # Errors
    ///
    /// Invalid properties or a conflicting named host object.
    pub fn new(props: &Props) -> Result<Self> {
        let mut r = props.reader();
        let name = r.or_str("touch", DEFAULT_TOUCH_PORT)?;
        let bus_name = r.optional_str("bus")?;
        let cs = ChipSelect(r.or_range("cs", 0u64, 0..=MAX_CS)? as u8);
        let width = r.or_range("width", 320u64, 2..=65535)? as u16;
        let height = r.or_range("height", 240u64, 2..=65535)? as u16;
        let swap = r.or("swap-xy", false)?;
        let cfg = Calibration {
            x: Axis {
                span: if swap { height } else { width },
                first: r.or_range("x-min", 0u64, 0..=4095)? as u16,
                last: r.or_range("x-max", 4095u64, 0..=4095)? as u16,
            },
            y: Axis {
                span: if swap { width } else { height },
                first: r.or_range("y-min", 0u64, 0..=4095)? as u16,
                last: r.or_range("y-max", 4095u64, 0..=4095)? as u16,
            },
            swap,
            pressure: r.or_range("pressure", 2048u64, 1..=4095)? as u16,
            temp0: r.or_range("temp0", 0u64, 0..=4095)? as u16,
            temp1: r.or_range("temp1", 0u64, 0..=4095)? as u16,
            vbat: r.or_range("vbat", 0u64, 0..=4095)? as u16,
            aux: r.or_range("aux", 0u64, 0..=4095)? as u16,
        };
        r.finish()?;
        let panel = touch::attach(props, name)?;
        *panel.pressure.lock() = cfg.pressure;
        let bus = bus_name
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let pins = SlavePins::new(Arc::new(Adc {
            panel: panel.clone(),
            cfg,
            wired: true,
        }));
        let pads = Arc::new(Pads {
            pins,
            panel,
            miso: Mutex::with_rank(LockRank::WIRE, None),
            held: AtomicBool::new(true),
        });
        Ok(Self { pads, bus, cs, cfg })
    }

    /// The host touch port.
    #[must_use]
    pub fn panel(&self) -> &Arc<Panel> {
        &self.pads.panel
    }

    /// A byte-oriented slave on a named or stand-alone SPI bus.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn SpiSlave> {
        Arc::new(Adc {
            panel: self.panel().clone(),
            cfg: self.cfg,
            wired: false,
        })
    }
}

impl Device for Xpt2046 {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if let Some(bus) = &self.bus {
            bus.attach(self.cs, self.slave())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Reset the ADC without lifting a pen held on the glass.
        {
            let mut s = self.panel().state.lock();
            s.control = 0;
            s.end_frame();
        }
        self.pads.pins.reset();
        self.pads.latch();
        self.panel().drive();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.panel().state.lock();
        w.write_u16(s.x)?;
        w.write_u16(s.y)?;
        w.write_u16(s.pressure)?;
        w.write_u8(s.incoming)?;
        w.write_u8(s.control)?;
        w.write_u16(s.reply)?;
        w.write_u8(s.remaining)?;
        // With 1-bit words no word can be partly received.
        let (_, tx, _, selected, sck, mosi, _) = self.pads.pins.snapshot();
        for bit in [
            s.measuring,
            tx != 0,
            selected,
            sck,
            mosi,
            self.pads.held.load(Ordering::Relaxed),
        ] {
            w.write_bool(bit)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let s = State {
            x: r.read_u16()?,
            y: r.read_u16()?,
            pressure: r.read_u16()?,
            incoming: r.read_u8()?,
            control: r.read_u8()?,
            reply: r.read_u16()?,
            remaining: r.read_u8()?,
            measuring: r.read_bool()?,
        };
        let tx = u32::from(r.read_bool()?);
        let selected = r.read_bool()?;
        let sck = r.read_bool()?;
        let mosi = r.read_bool()?;
        let held = r.read_bool()?;
        if s.pressure > FULL
            || s.incoming >= START
            || s.remaining > 13
            || (s.control != 0 && s.control < START)
            || (s.remaining > 9 && s.control & MODE_8 != 0)
            || (s.remaining == 0 && s.reply != 0)
        {
            return Err(Error::State(String::from("invalid XPT2046 state")));
        }
        *self.panel().state.lock() = s;
        self.pads
            .pins
            .restore((0, tx, 0, selected, sck, mosi, selected));
        self.pads.held.store(held, Ordering::Relaxed);
        self.pads.drive_miso();
        self.panel().drive();
        Ok(())
    }

    fn sink(&self, port: &str, _sources: &[WireId]) -> Option<SinkPin> {
        let line = match port {
            pin::SCK_NAME => pin::SCK,
            pin::MOSI_NAME => pin::MOSI,
            pin::CS_NAME => pin::CS,
            _ => return None,
        };
        Some(SinkPin {
            sink: self.pads.clone(),
            line,
        })
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            pin::MISO_NAME => *self.pads.miso.lock() = Some(source),
            PENIRQ_PIN => *self.panel().irq.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: String::from("XPT2046 outputs are miso and penirq"),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        match port {
            pin::MISO_NAME => self.pads.drive_miso(),
            PENIRQ_PIN => self.panel().drive(),
            _ => {}
        }
    }
}

impl Instance for Xpt2046 {}

/// The XPT2046 device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "XPT2046 resistive touch ADC with SPI and active-low PENIRQ",
    properties: &[
        PropertySpec {
            name: "touch",
            kind: ValueKind::Str,
            required: false,
            summary: "host touch port (default touch)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "optional named SPI bus",
        },
        PropertySpec {
            name: "cs",
            kind: ValueKind::Uint,
            required: false,
            summary: "chip select on the named bus (default 0)",
        },
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "display width in pixels (default 320)",
        },
        PropertySpec {
            name: "height",
            kind: ValueKind::Uint,
            required: false,
            summary: "display height in pixels (default 240)",
        },
        PropertySpec {
            name: "swap-xy",
            kind: ValueKind::Bool,
            required: false,
            summary: "map display Y to ADC X and display X to ADC Y",
        },
        PropertySpec {
            name: "x-min",
            kind: ValueKind::Uint,
            required: false,
            summary: "first pixel X code (default 0)",
        },
        PropertySpec {
            name: "x-max",
            kind: ValueKind::Uint,
            required: false,
            summary: "last pixel X code (default 4095)",
        },
        PropertySpec {
            name: "y-min",
            kind: ValueKind::Uint,
            required: false,
            summary: "first pixel Y code (default 0)",
        },
        PropertySpec {
            name: "y-max",
            kind: ValueKind::Uint,
            required: false,
            summary: "last pixel Y code (default 4095)",
        },
        PropertySpec {
            name: "pressure",
            kind: ValueKind::Uint,
            required: false,
            summary: "pointer pressure code (default 2048)",
        },
        PropertySpec {
            name: "temp0",
            kind: ValueKind::Uint,
            required: false,
            summary: "TEMP0 ADC code (default 0)",
        },
        PropertySpec {
            name: "temp1",
            kind: ValueKind::Uint,
            required: false,
            summary: "TEMP1 ADC code (default 0)",
        },
        PropertySpec {
            name: "vbat",
            kind: ValueKind::Uint,
            required: false,
            summary: "VBAT ADC code (default 0)",
        },
        PropertySpec {
            name: "aux",
            kind: ValueKind::Uint,
            required: false,
            summary: "AUX ADC code (default 0)",
        },
    ],
    construct: |props| Ok(Box::new(Xpt2046::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Xpt2046::new(props)?)))
}

/// The validator's view of this class.
#[must_use]
pub fn schema() -> rsemu_core::machine::validate::ClassSchema {
    use rsemu_core::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("touch", ValueKind::Str))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("cs", ValueKind::Uint).range(0, MAX_CS))
        .prop(PropSchema::new("width", ValueKind::Uint).range(2, 65535))
        .prop(PropSchema::new("height", ValueKind::Uint).range(2, 65535))
        .prop(PropSchema::new("swap-xy", ValueKind::Bool))
        .prop(PropSchema::new("x-min", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("x-max", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("y-min", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("y-max", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("pressure", ValueKind::Uint).range(1, 4095))
        .prop(PropSchema::new("temp0", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("temp1", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("vbat", ValueKind::Uint).range(0, 4095))
        .prop(PropSchema::new("aux", ValueKind::Uint).range(0, 4095))
        .port(pin::CS_NAME, PortDir::In)
        .port(pin::SCK_NAME, PortDir::In)
        .port(pin::MOSI_NAME, PortDir::In)
        .port(pin::MISO_NAME, PortDir::Out)
        .port(PENIRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
