//! Baseline sequential JPEG from the sensor's YCbCr 4:2:2 sample pairs.
//!
//! ITU-T T.81 (09/92), A.3.3 and A.3.4 for the forward DCT and
//! quantisation, Annex B for the marker syntax, C.2 and F.1.2 for Huffman
//! coding. The cosine basis, zig-zag order and Annex K Huffman tables are
//! shared facts with rsemu-dev-stm32's jpeg/decode.rs. The entropy writer
//! adapts that crate's test encoder. Process one 16 × 8 MCU at a time,
//! replicating the last column and row outside the visible rectangle.
//!
//! The OV2640's transfer from QS to table entries is a model choice.
//! Use the T.81 example tables at the reset value (QS 12), scale linearly
//! with QS and round to the nearest nonzero, baseline-sized entry.

use alloc::vec::Vec;

/// The natural (row-major) index of each zig-zag position (T.81 Figure A.6).
const ZIGZAG: [u8; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// `C(u)/2 · cos((2x+1)uπ/16)` scaled by 2^13 and rounded, indexed
/// `[u][x]` — one dimension of A.3.3's forward DCT.
const DCT: [[i32; 8]; 8] = [
    [2896, 2896, 2896, 2896, 2896, 2896, 2896, 2896],
    [4017, 3406, 2276, 799, -799, -2276, -3406, -4017],
    [3784, 1567, -1567, -3784, -3784, -1567, 1567, 3784],
    [3406, -799, -4017, -2276, 2276, 4017, 799, -3406],
    [2896, -2896, -2896, 2896, 2896, -2896, -2896, 2896],
    [2276, -4017, 799, 3406, -3406, -799, 4017, -2276],
    [1567, -3784, 3784, -1567, -1567, 3784, -3784, 1567],
    [799, -2276, 3406, -4017, 4017, -3406, 2276, -799],
];

/// T.81 Table K.3: the luminance DC table's `BITS` and `HUFFVAL`.
const DC_LUM_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
/// T.81 Table K.4: the chrominance DC table's `BITS`.
const DC_CHR_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
/// Both DC tables' `HUFFVAL`: the categories 0-11 in order.
const DC_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
/// T.81 Table K.5 as K.3.3.2 lists it: the luminance AC table's `BITS`.
const AC_LUM_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
/// The luminance AC table's `HUFFVAL` (K.3.3.2).
const AC_LUM_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];
/// T.81 Table K.6: the chrominance AC table's `BITS` (K.3.3.2).
const AC_CHR_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
/// The chrominance AC table's `HUFFVAL` (K.3.3.2).
const AC_CHR_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

/// T.81 tables K.1 and K.2 in natural order.
#[rustfmt::skip]
const LUMA: [u8; 64] = [
    16, 11, 10, 16, 24,  40,  51,  61,
    12, 12, 14, 19, 26,  58,  60,  55,
    14, 13, 16, 24, 40,  57,  69,  56,
    14, 17, 22, 29, 51,  87,  80,  62,
    18, 22, 37, 56, 68, 109, 103,  77,
    24, 35, 55, 64, 81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103,  99,
];

#[rustfmt::skip]
const CHROMA: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
];

/// Table in transmission order, also used to divide the DCT coefficients.
fn quantisation(base: &[u8; 64], qs: u8) -> [u8; 64] {
    let scale = u16::from((qs & 0x3f).max(1));
    let unit = u16::from(super::ov2640::DEFAULT_QS);
    ZIGZAG.map(|i| {
        let entry = u16::from(base[usize::from(i)]);
        ((entry * scale + unit / 2) / unit).clamp(1, 255) as u8
    })
}

/// Round to nearest with ties away from zero.
fn quantise(value: i64, divisor: i64) -> i32 {
    let magnitude = (value.abs() + divisor / 2) / divisor;
    (value.signum() * magnitude) as i32
}

/// Level-shift, transform and quantise into zig-zag order. Keeping all
/// 13 fractional bits in each pass needs at most 8 × 128 × 4096 in the
/// first pass and 64 × 128 × 4096² in the second.
fn coefficients(block: &[u8; 64], qt: &[u8; 64]) -> [i32; 64] {
    // In particular both chroma planes of a grey scene are constant.
    if block.iter().all(|&v| v == block[0]) {
        let mut out = [0; 64];
        out[0] = quantise(8 * (i64::from(block[0]) - 128), i64::from(qt[0]));
        return out;
    }
    let mut rows = [[0i32; 8]; 8];
    for (row, samples) in rows.iter_mut().zip(block.as_chunks::<8>().0) {
        for (cell, basis) in row.iter_mut().zip(&DCT) {
            *cell = samples
                .iter()
                .zip(basis)
                .map(|(&sample, &weight)| (i32::from(sample) - 128) * weight)
                .sum();
        }
    }
    core::array::from_fn(|k| {
        let index = usize::from(ZIGZAG[k]);
        let (v, u) = (index / 8, index % 8);
        let coefficient = rows
            .iter()
            .zip(&DCT[v])
            .map(|(row, &weight)| i64::from(row[u]) * i64::from(weight))
            .sum();
        quantise(coefficient, i64::from(qt[k]) << 26)
    })
}

type Codes = [(u16, u8); 256];

/// Canonical codes indexed by symbol, built from the tables sent in DHT.
const fn codes(counts: &[u8; 16], values: &[u8]) -> Codes {
    let mut out = [(0, 0); 256];
    let (mut code, mut symbol, mut len) = (0u16, 0, 1);
    while len <= 16 {
        let end = symbol + counts[len - 1] as usize;
        while symbol < end {
            out[values[symbol] as usize] = (code, len as u8);
            symbol += 1;
            code += 1;
        }
        code <<= 1;
        len += 1;
    }
    out
}

static DC: [Codes; 2] = [codes(&DC_LUM_BITS, &DC_VALS), codes(&DC_CHR_BITS, &DC_VALS)];
static AC: [Codes; 2] = [
    codes(&AC_LUM_BITS, &AC_LUM_VALS),
    codes(&AC_CHR_BITS, &AC_CHR_VALS),
];

#[derive(Default)]
struct Writer {
    bytes: Vec<u8>,
    pending: u32,
    bits: u8,
}

impl Writer {
    fn segment(&mut self, marker: u8, body: &[u8]) {
        self.bytes.extend([0xff, marker]);
        self.bytes.extend(((body.len() + 2) as u16).to_be_bytes());
        self.bytes.extend(body);
    }

    fn header(&mut self, width: u16, height: u16, tables: &[[u8; 64]; 2]) {
        self.bytes.extend([0xff, 0xd8]); // SOI
        let mut body = Vec::new();
        for (id, table) in tables.iter().enumerate() {
            body.push(id as u8);
            body.extend(table);
        }
        self.segment(0xdb, &body); // DQT
        let [h0, h1] = height.to_be_bytes();
        let [w0, w1] = width.to_be_bytes();
        // SOF0: Y has two blocks horizontally, Cb and Cr have one each.
        self.segment(
            0xc0,
            &[8, h0, h1, w0, w1, 3, 1, 0x21, 0, 2, 0x11, 1, 3, 0x11, 1],
        );
        body.clear();
        for (id, counts, values) in [
            (0x00, &DC_LUM_BITS, &DC_VALS[..]),
            (0x10, &AC_LUM_BITS, &AC_LUM_VALS[..]),
            (0x01, &DC_CHR_BITS, &DC_VALS[..]),
            (0x11, &AC_CHR_BITS, &AC_CHR_VALS[..]),
        ] {
            body.push(id);
            body.extend(counts);
            body.extend(values);
        }
        self.segment(0xc4, &body); // DHT
        self.segment(0xda, &[3, 1, 0, 2, 0x11, 3, 0x11, 0, 63, 0]); // SOS
    }

    /// Append up to 16 bits MSB first. At most seven are still buffered.
    fn put(&mut self, value: u32, len: u8) {
        self.pending = (self.pending << len) | value;
        self.bits += len;
        while self.bits >= 8 {
            self.bits -= 8;
            let byte = (self.pending >> self.bits) as u8;
            self.bytes.push(byte);
            if byte == 0xff {
                self.bytes.push(0);
            }
        }
    }

    fn symbol(&mut self, (code, len): (u16, u8)) {
        debug_assert_ne!(len, 0);
        self.put(u32::from(code), len);
    }

    /// A run/category symbol and the value's additional bits (F.1.2.1).
    fn value(&mut self, table: &Codes, run: usize, value: i32) {
        let size = (32 - value.unsigned_abs().leading_zeros()) as u8;
        self.symbol(table[(run << 4) | usize::from(size)]);
        let bits = if value < 0 { value - 1 } else { value };
        self.put(bits as u32 & ((1 << size) - 1), size);
    }

    fn block(&mut self, zz: &[i32; 64], table: usize, previous: &mut i32) {
        self.value(&DC[table], 0, zz[0] - *previous);
        *previous = zz[0];
        let ac = &AC[table];
        let mut run = 0;
        for &v in &zz[1..] {
            if v == 0 {
                run += 1;
                continue;
            }
            while run >= 16 {
                self.symbol(ac[0xf0]);
                run -= 16;
            }
            self.value(ac, run, v);
            run = 0;
        }
        if run != 0 {
            self.symbol(ac[0]); // EOB
        }
    }

    fn finish(mut self) -> Vec<u8> {
        if self.bits != 0 {
            let n = 8 - self.bits;
            self.put((1 << n) - 1, n);
        }
        self.bytes.extend([0xff, 0xd9]); // EOI
        self.bytes
    }
}

pub(super) fn encode(
    width: u16,
    height: u16,
    qs: u8,
    pixel: impl Fn(u32, u32) -> (u8, u8, u8),
) -> Vec<u8> {
    let tables = [quantisation(&LUMA, qs), quantisation(&CHROMA, qs)];
    let mut writer = Writer::default();
    writer.header(width, height, &tables);
    let mut previous = [0; 3];
    let (width, height) = (u32::from(width), u32::from(height));
    for top in (0..height).step_by(8) {
        for left in (0..width).step_by(16) {
            let mut blocks = [[0u8; 64]; 4];
            for row in 0..8 {
                let y = (top + row).min(height - 1);
                for pair in 0..8 {
                    let x = left + 2 * pair;
                    let a = pixel(x.min(width - 1), y);
                    let b = pixel((x + 1).min(width - 1), y);
                    let [y0, cb, y1, cr] = super::yuv_pair(a, b);
                    let i = (row * 8 + pair) as usize;
                    let j = (row * 8 + 2 * (pair % 4)) as usize;
                    let luma = &mut blocks[(pair / 4) as usize];
                    luma[j] = y0;
                    luma[j + 1] = y1;
                    blocks[2][i] = cb;
                    blocks[3][i] = cr;
                }
            }
            for (samples, component) in blocks.iter().zip([0, 0, 1, 2]) {
                let table = usize::from(component != 0);
                writer.block(
                    &coefficients(samples, &tables[table]),
                    table,
                    &mut previous[component],
                );
            }
        }
    }
    writer.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_fourth_cosine_along_each_axis_has_one_nonzero_coefficient() {
        // Basis u=4 has equal magnitude and signs +--++--+. A block
        // following that wave at ±16 gives 8×16 at (4,0) or (0,4).
        let wave = [144, 112, 112, 144, 144, 112, 112, 144];
        for (stride, position) in [(1, 14), (8, 10)] {
            let samples = core::array::from_fn(|i| wave[(i / stride) % 8]);
            let mut expected = [0; 64];
            expected[position] = 128;
            assert_eq!(coefficients(&samples, &[1; 64]), expected);
        }
    }

    #[test]
    fn qs_uses_six_bits_and_never_emits_zero_or_wide_quantisation_entries() {
        assert_eq!(quantisation(&LUMA, 0), quantisation(&LUMA, 1));
        assert_eq!(quantisation(&CHROMA, 0xcc), quantisation(&CHROMA, 12));
        assert_eq!(quantisation(&LUMA, 0)[0], 1);
        assert_eq!(quantisation(&CHROMA, 63)[63], 255);
    }

    #[test]
    fn a_padded_ff_is_stuffed_before_eoi() {
        let mut writer = Writer::default();
        writer.put(0xfff, 12);
        assert_eq!(writer.finish(), [0xff, 0, 0xff, 0, 0xff, 0xd9]);
    }
}
