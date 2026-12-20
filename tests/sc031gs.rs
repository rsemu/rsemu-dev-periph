//! SmartSens monochrome capture through a registered I²C target and DVP port.
#![cfg(feature = "dev-camera")]

mod common;

use rsemu_bus::i2c::{Ack, Address, Direction, buses};
use rsemu_core::machine::build;
use rsemu_dev_periph::camera::{Image, dvp, scene};

#[test]
fn sensor_streams_the_center_of_a_synthetic_scene_and_restores_it() {
    let catalog = common::catalog();
    let options = catalog.build_options();
    let hosts = &options.realize.hosts;
    let bus = buses::open(hosts, "sccb").unwrap();
    let port = dvp::open(hosts, "dcmi").unwrap();
    let scene = scene::open(hosts, "lens").unwrap();
    let source = r#"
        machine "camera" {
          object sensor "camera.sensor" {
            model = "sc031gs", bus = "sccb", port = "dcmi", scene = "lens"
          }
        }
    "#;
    let mut m = build("camera.machine", source, catalog.registry(), &options).unwrap();
    let address = Address::Seven(0x30);
    assert_eq!(bus.start(address, Direction::Write), Ack::Ack);
    assert_eq!(bus.write(0x31), Ack::Ack);
    assert_eq!(bus.write(7), Ack::Ack);
    assert_eq!(bus.start(address, Direction::Read), Ack::Ack);
    assert_eq!(bus.read(Ack::Ack), 0);
    assert_eq!(bus.read(Ack::Nack), 0x31);
    bus.stop();
    let write = |register: u16, value: u8| {
        assert_eq!(bus.start(address, Direction::Write), Ack::Ack);
        for v in register.to_be_bytes() {
            assert_eq!(bus.write(v), Ack::Ack);
        }
        assert_eq!(bus.write(value), Ack::Ack);
        bus.stop();
    };
    let mut gray = vec![0; 640 * 480];
    gray[140 * 640 + 220] = 51;
    gray[339 * 640 + 419] = 245;
    scene.show(Some(Image::gray8(640, 480, gray).unwrap()));
    // A centered 200 × 200 active window with the four-pixel border.
    for (reg, value) in [
        (0x3208, 200u16),
        (0x320a, 200),
        (0x3210, 144),
        (0x3212, 224),
    ] {
        let [hi, lo] = value.to_be_bytes();
        write(reg, hi);
        write(reg + 1, lo);
    }
    assert!(port.frame().is_none());
    write(0x0100, 1);
    let frame = port.frame().unwrap();
    assert_eq!(frame.lines.len(), 200);
    assert_eq!(frame.line_samples, 200);
    assert_eq!(frame.lines[0][0], 51);
    assert_eq!(frame.lines[199][199], 245);
    let snapshot = m.save().unwrap();
    scene.show(None);
    write(0x0103, 1);
    assert!(port.frame().is_none());
    m.load(&snapshot).unwrap();
    assert_eq!(port.frame().unwrap(), frame);
}
