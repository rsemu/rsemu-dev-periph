//! SmartSens SC031GS, monochrome parallel output.
//!
//! Register facts from Espressif's [esp32-camera] at 823cf9d4056e47a926a095d9f7a3a250a9ee99cd:
//!
//! * `driver/include/sensor.h` (MIT, © 2013–2014 Ibrahim Abdelkader):
//!   SCCB address and product ID.
//! * `sensors/private_include/sc031gs_settings.h` (Apache-2.0, © 2022–2023
//!   Espressif Systems (Shanghai) PTE LTD): software reset, stream control,
//!   output window, and the VGA and 200×200 DVP profiles.
//! * `sensors/sc031gs.c` (Apache-2.0, Espressif), lines 38–46, 104–118,
//!   219–246 and 299–302: ID byte order, mirror and flip pairs, ten-bit
//!   geometry and the four-pixel origin used for a centred window.
//!
//! [esp32-camera]: https://github.com/espressif/esp32-camera/tree/823cf9d4056e47a926a095d9f7a3a250a9ee99cd
//!
//! The scene fills 640×480 active pixels. The model starts in standby
//! with a full output window. The timing model treats 320C:D and 320E:F
//! as line and frame totals with the DVP port's default polarities. These
//! are modelling choices. Analogue readout windows, exposure, strobe,
//! MIPI, clock setup and start-up delays are outside this model.

use super::sensor::{Decoded, Regs, Spec};
use super::{Crop, DvpTiming, Model, PixelFormat, Render};

const WIDTH: u32 = 640;
const HEIGHT: u32 = 480;
const BORDER: u32 = 4;

pub(super) static SPEC: Spec = Spec {
    model: Model::Sc031gs,
    address: 0x30,
    // Direct 16-bit addressing. The upper byte is the page.
    pages: 256,
    page_select: None,
    shared_from: None,
    chip_id: 0x0031,
    id_regs: &[(0x31, 0x07), (0x31, 0x08)],
    defaults,
    read_only: |_, _| false,
    soft_reset: |page, reg, value| page == 0x01 && reg == 0x03 && value & 1 != 0,
    decode,
};

fn defaults(page: usize, r: &mut [u8; 256]) {
    if page == 0x32 {
        for (offset, value) in [
            (8, WIDTH),
            (10, HEIGHT),
            (12, 0x036e),
            (14, 0x0472),
            (16, BORDER),
            (18, BORDER),
        ] {
            r[offset..offset + 2].copy_from_slice(&(value as u16).to_be_bytes());
        }
    }
}

fn decode(regs: &Regs) -> Decoded {
    let window = |reg| regs.r16(0x32, reg, 3, reg + 1);
    let width = window(0x08).min(WIDTH);
    let height = window(0x0a).min(HEIGHT);
    let x = window(0x12).saturating_sub(BORDER).min(WIDTH - width);
    let y = window(0x10).saturating_sub(BORDER).min(HEIGHT - height);
    let orientation = regs.r(0x32, 0x21);
    let line = regs.r16(0x32, 0x0c, 0xff, 0x0d);
    let frame = regs.r16(0x32, 0x0e, 0xff, 0x0f);
    Decoded {
        render: Render::new(PixelFormat::Mono8, width, height)
            .with_crop(Crop::new(WIDTH, HEIGHT, x, y, width, height))
            .oriented(orientation & 0x06 == 0x06, orientation & 0x60 == 0x60),
        timing: DvpTiming::new(
            line.saturating_sub(width).max(1),
            frame.saturating_sub(height).max(1),
        ),
        streaming: regs.bit(1, 0, 0) && width != 0 && height != 0,
    }
}
