use super::*;
use alloc::vec::Vec;
use rsemu_core::state::{MachineShape, Migrations, StateReader, StateWriter};
use rsemu_core::wire::Wire;

fn attach(d: &Xpt2046, port: &str) -> WireSource {
    let id = WireId(1);
    let source = WireSource::new(Wire::builder().source(id).build_shared(), id);
    d.connect(port, source.clone()).unwrap();
    d.announce(port);
    source
}

fn convert(bus: &SpiBus, command: u8) -> u32 {
    bus.select(Some(ChipSelect(0)));
    assert_eq!(bus.transfer(u32::from(command)), 0);
    let hi = bus.peek();
    assert_eq!(hi, bus.transfer(0));
    let raw = hi << 8 | bus.transfer(0);
    bus.select(None);
    assert_eq!(raw & 0x8007, 0);
    raw >> 3
}

fn setup(props: Props) -> (Xpt2046, SpiBus, WireSource) {
    let d = Xpt2046::new(&props).unwrap();
    let bus = SpiBus::new();
    bus.attach(ChipSelect(0), d.slave()).unwrap();
    let irq = attach(&d, PENIRQ_PIN);
    (d, bus, irq)
}

#[test]
fn pressure_is_zero_with_the_pen_up_and_tracks_the_host_when_down() {
    let (d, bus, irq) = setup(Props::new());
    assert_eq!(irq.level(), Level::High);
    for pressure in [0, 1, 2, 941, 2048, 4095, 65535, 0] {
        d.panel().set(319, 239, pressure);
        let z1 = convert(&bus, 0xb0);
        let z2 = convert(&bus, 0xc0);
        assert!(z1 <= z2 && z2 <= 4095);
        assert_eq!(4095 + z1 - z2, u32::from(pressure.min(4095)));
        let expected = if pressure > 0 { 4095 } else { 0 };
        assert_eq!(
            (convert(&bus, 0xd0), convert(&bus, 0x90)),
            (expected, expected)
        );
        assert_eq!(irq.level().is_low(), pressure > 0);
    }
}

#[test]
fn swapped_calibration_clamps_pixels_and_can_reverse_an_axis() {
    let (d, bus, _) = setup(
        Props::new()
            .with("width", 301u64)
            .with("height", 101u64)
            .with("swap-xy", true)
            .with("x-min", 3800u64)
            .with("x-max", 200u64)
            .with("y-min", 500u64)
            .with("y-max", 3500u64),
    );
    for (x, y, raw) in [
        (0, 0, (3800, 500)),
        (75, 50, (2000, 1250)),
        (65535, 500, (200, 3500)),
    ] {
        d.panel().press(x, y);
        assert_eq!((convert(&bus, 0xd0), convert(&bus, 0x90)), raw);
        assert_eq!((convert(&bus, 0xd4), convert(&bus, 0x94)), raw);
    }
    for (name, bad) in [
        ("cs", MAX_CS + 1),
        ("pressure", 0),
        ("width", 1),
        ("x-min", 4096),
        ("aux", 4096),
    ] {
        assert!(Xpt2046::new(&Props::new().with(name, bad)).is_err());
    }
}

#[test]
fn serial_stream_has_a_null_bit_and_supports_overlapping_commands() {
    let (d, bus, _) = setup(Props::new().with("width", 4096u64).with("height", 4096u64));
    d.panel().press(0x5ab, 0xcd3);
    assert_eq!(convert(&bus, 0xd8), 0x5a0);
    bus.select(Some(ChipSelect(0)));
    assert_eq!(bus.transfer(0), 0);
    assert_eq!(bus.transfer(0xd0), 0);
    d.panel().press(0, 0xcde); // X was captured with the command.
    assert_eq!(bus.transfer(0), 0x2d);
    assert_eq!(bus.transfer(0x90), 0x58);
    assert_eq!(bus.transfer(0), 0x66);
    assert_eq!(bus.transfer(0), 0xf0);
    bus.transfer(0xd0);
    bus.select(None);
    assert_eq!(convert(&bus, 0x90), 0xcde);
}

#[test]
fn start_bit_can_follow_leading_zeroes_and_repeat_at_the_minimum_interval() {
    let (d, bus, _) = setup(Props::new().with("width", 4096u64).with("height", 4096u64));
    d.panel().press(0x5ab, 0xcde);
    for (first, interval, expected) in [(0xd0u64, 14, 0x5ab), (0xd8, 10, 0x5a0)] {
        // Six bytes. Three leading zeroes, then X and Y separated by
        // 14 or 10 clocks respectively (start on clock 15 or 11).
        let stream = (first << 37) | (0x90u64 << (37 - interval));
        let mut answer = 0u64;
        bus.select(Some(ChipSelect(0)));
        for byte in &stream.to_be_bytes()[2..] {
            answer = (answer << 8) | u64::from(bus.transfer(u32::from(*byte)));
        }
        bus.select(None);
        assert_eq!(answer, (expected << 24) | (0xcde << (24 - interval)));
    }
}

#[test]
fn power_bits_gate_penirq_and_single_ended_inputs_select_their_own_codes() {
    let (d, bus, irq) = setup(
        Props::new()
            .with("aux", 0xaceu64)
            .with("temp0", 1100u64)
            .with("temp1", 1093u64)
            .with("vbat", 2032u64),
    );
    bus.select(Some(ChipSelect(0)));
    bus.transfer(0xd0);
    assert!(irq.level().is_low(), "panel conversion drives PENIRQ low");
    bus.select(None);
    assert!(irq.level().is_high());
    d.panel().press(100, 20);
    for pd in [1, 3, 2, 0] {
        bus.select(Some(ChipSelect(0)));
        bus.transfer(0xe4 | pd);
        assert!(irq.level().is_high(), "AUX measurement");
        assert_eq!((bus.transfer(0) << 8 | bus.transfer(0)) >> 3, 0xace);
        bus.select(None);
        assert_eq!(irq.level().is_low(), pd & 1 == 0);
    }
    assert_eq!(convert(&bus, 0xe0), 0);
    assert_eq!(convert(&bus, 0x84), 1100);
    assert_eq!(convert(&bus, 0xf4), 1093);
    assert_eq!(convert(&bus, 0xa4), 2032);
    convert(&bus, 0x91);
    assert!(irq.level().is_high());
    d.reset(ResetKind::Cold);
    assert!(irq.level().is_low(), "reset enables a held pen");
}

fn save(d: &Xpt2046) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tp", CLASS_NAME).unwrap();
    let mut wr = StateWriter::new(shape);
    d.save(&mut wr.chunk("tp", CLASS_NAME, CLASS.version).unwrap())
        .unwrap();
    wr.to_vec().unwrap()
}

struct Gpio {
    d: Xpt2046,
    sck: SinkPin,
    mosi: SinkPin,
    cs: SinkPin,
    miso: WireSource,
    irq: WireSource,
}

fn set(pad: &SinkPin, high: bool) {
    pad.sink
        .set_level(WireId(7), pad.line, Level::from_bool(high));
}

impl Gpio {
    fn new() -> Self {
        let d = Xpt2046::new(&Props::new().with("width", 4096u64)).unwrap();
        Self {
            sck: d.sink("sck", &[]).unwrap(),
            mosi: d.sink("mosi", &[]).unwrap(),
            cs: d.sink("cs", &[]).unwrap(),
            miso: attach(&d, "miso"),
            irq: attach(&d, "penirq"),
            d,
        }
    }

    fn shift(&self, mosi: u32, bits: u8) -> u32 {
        let mut reply = 0;
        for i in (0..bits).rev() {
            set(&self.mosi, mosi & (1 << i) != 0);
            let before = self.miso.level();
            set(&self.sck, true);
            assert_eq!(
                before,
                self.miso.level(),
                "DOUT must hold while DCLK is high"
            );
            reply = (reply << 1) | u32::from(self.miso.level().as_bool());
            set(&self.sck, false);
        }
        reply
    }
}

#[test]
fn bit_banged_24_clock_reads_and_aborted_commands() {
    let gpio = Gpio::new();
    set(&gpio.cs, true);
    assert_eq!(gpio.shift(0, 8), 255);
    gpio.d.panel().set(0xabc, 239, 1537);
    for (cmd, adc) in [(0xb0, 769), (0xc0, 3327), (0xd0, 0xabc), (0x90, 0xfff)] {
        set(&gpio.cs, false);
        gpio.shift(0xff, 5);
        set(&gpio.cs, true);
        set(&gpio.cs, false);
        assert_eq!(gpio.shift(cmd << 16, 24), adc << 3);
        set(&gpio.cs, true);
        assert!(gpio.miso.level().is_high());
        assert!(gpio.irq.level().is_low());
    }
    set(&gpio.cs, false);
    gpio.shift(0xd10000, 24);
    set(&gpio.cs, true);
    assert!(gpio.irq.level().is_high());
}

#[test]
fn snapshot_mid_clock_restores_the_held_bit_and_in_flight_conversion() {
    let first = Gpio::new();
    first.d.panel().press(0xbca, 0);
    set(&first.cs, false);
    first.shift(0xd0, 8);
    set(&first.sck, true); // null bit held, next bit is one
    assert!(first.miso.level().is_low());
    let bytes = save(&first.d);
    let back = Gpio::new();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("tp", CLASS_NAME, CLASS.version, &Migrations::new())
        .unwrap();
    back.d.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&back.d), bytes);
    for gpio in [&first, &back] {
        assert!(gpio.irq.level().is_low());
        assert!(gpio.miso.level().is_low());
        set(&gpio.sck, false);
        assert!(gpio.miso.level().is_high());
        assert_eq!(gpio.shift(0, 15), 0xbca << 3);
        set(&gpio.cs, true);
        assert_eq!(gpio.d.panel().contact(), Some((0xbca, 0, 2048)));
    }
    assert_eq!(save(&back.d), save(&first.d));
}

#[test]
fn gpio_preserves_unaligned_commands_and_releases_penirq_before_the_last_bit() {
    let gpio = Gpio::new();
    gpio.d.panel().press(0x723, 50);
    set(&gpio.cs, false);
    gpio.shift(0, 3);
    gpio.shift(0xd1, 8);
    assert_eq!(gpio.shift(0, 11), 0x723 >> 2);
    assert!(gpio.irq.level().is_low());
    set(&gpio.sck, true);
    assert!(gpio.miso.level().is_high());
    assert!(gpio.irq.level().is_low());
    set(&gpio.sck, false);
    assert!(gpio.irq.level().is_high());
    assert_eq!(gpio.shift(0, 4), 8);
    set(&gpio.cs, true);
}
