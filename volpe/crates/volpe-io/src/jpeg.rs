//! Baseline JPEG export for Volpe Studio: sequential DCT, Huffman coding, 4:4:4.
//!
//! Hand-rolled encoder using the standard Annex K quantization and Huffman
//! tables scaled by a 1..100 quality factor. Grayscale images use one component;
//! RGB and RGBA use three (Y, Cb, Cr) with no chroma subsampling (alpha is
//! dropped). Dimensions are padded to a multiple of eight by edge replication;
//! the frame header keeps the real size. No external dependencies.

use std::io::Write;

use crate::image::Image;
use crate::IoError;

/// Natural-order zigzag scan of an 8x8 block.
const ZIGZAG: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

/// Standard luminance quantization table (quality 50), natural order.
const QUANT_LUMA: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
    92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];

/// Standard chrominance quantization table (quality 50), natural order.
const QUANT_CHROMA: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];

const DC_LUMA_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_LUMA_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const DC_CHROMA_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_CHROMA_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const AC_LUMA_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUMA_VALS: [u8; 162] = [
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

const AC_CHROMA_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROMA_VALS: [u8; 162] = [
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

/// Canonical Huffman code and bit length per symbol byte.
struct Huffman {
    codes: [u16; 256],
    sizes: [u8; 256],
}

impl Huffman {
    fn new(bits: &[u8; 16], values: &[u8]) -> Huffman {
        let mut codes = [0u16; 256];
        let mut sizes = [0u8; 256];
        let mut code = 0u16;
        let mut k = 0usize;
        for len in 1..=16usize {
            for _ in 0..bits[len - 1] {
                let sym = values[k] as usize;
                codes[sym] = code;
                sizes[sym] = len as u8;
                k += 1;
                code += 1;
            }
            code <<= 1;
        }
        Huffman { codes, sizes }
    }
}

/// MSB-first bit writer with JPEG byte stuffing (0xFF followed by 0x00).
struct BitWriter<'a, W: Write> {
    w: &'a mut W,
    buf: u32,
    nbits: u32,
}

impl<'a, W: Write> BitWriter<'a, W> {
    fn new(w: &'a mut W) -> BitWriter<'a, W> {
        BitWriter { w, buf: 0, nbits: 0 }
    }

    fn put(&mut self, code: u16, size: u8) -> Result<(), IoError> {
        if size == 0 {
            return Ok(());
        }
        self.buf = (self.buf << size) | (u32::from(code) & ((1u32 << size) - 1));
        self.nbits += u32::from(size);
        while self.nbits >= 8 {
            self.nbits -= 8;
            let byte = ((self.buf >> self.nbits) & 0xff) as u8;
            self.buf &= (1u32 << self.nbits) - 1;
            self.w.write_all(&[byte])?;
            if byte == 0xff {
                self.w.write_all(&[0x00])?;
            }
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<(), IoError> {
        if self.nbits > 0 {
            let pad = 8 - self.nbits;
            let byte = (((self.buf << pad) & 0xff) | ((1u32 << pad) - 1)) as u8;
            self.w.write_all(&[byte])?;
            if byte == 0xff {
                self.w.write_all(&[0x00])?;
            }
            self.buf = 0;
            self.nbits = 0;
        }
        Ok(())
    }
}

/// Bit category and the additional-bit payload for a signed coefficient.
fn magnitude(v: i32) -> (u8, u16) {
    let a = v.unsigned_abs();
    let mut size = 0u8;
    let mut tmp = a;
    while tmp > 0 {
        size += 1;
        tmp >>= 1;
    }
    let bits = if v < 0 { (v + (1i32 << size) - 1) as u16 } else { v as u16 };
    (size, bits)
}

/// Scales a standard quantization table by quality (libjpeg formula), clamped 1..255.
fn scale_quant(base: &[u8; 64], quality: u32) -> [u8; 64] {
    let scale = if quality < 50 { 5000 / quality } else { 200 - 2 * quality };
    let mut out = [0u8; 64];
    for i in 0..64 {
        let q = (u32::from(base[i]) * scale + 50) / 100;
        out[i] = q.clamp(1, 255) as u8;
    }
    out
}

/// Separable forward 8x8 DCT-II. `cos[x][u] = cos((2x+1) u pi / 16)`.
fn fdct(block: &mut [f64; 64], cos: &[[f64; 8]; 8]) {
    let mut tmp = [0.0f64; 64];
    for y in 0..8 {
        for u in 0..8 {
            let cu = if u == 0 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 };
            let mut s = 0.0;
            for x in 0..8 {
                s += block[y * 8 + x] * cos[x][u];
            }
            tmp[y * 8 + u] = 0.5 * cu * s;
        }
    }
    for u in 0..8 {
        for v in 0..8 {
            let cv = if v == 0 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 };
            let mut s = 0.0;
            for y in 0..8 {
                s += tmp[y * 8 + u] * cos[y][v];
            }
            block[v * 8 + u] = 0.5 * cv * s;
        }
    }
}

fn write_marker<W: Write>(w: &mut W, marker: u8, payload: &[u8]) -> Result<(), IoError> {
    let len = (payload.len() + 2) as u16;
    w.write_all(&[0xff, marker])?;
    w.write_all(&len.to_be_bytes())?;
    w.write_all(payload)?;
    Ok(())
}

fn write_dqt<W: Write>(w: &mut W, id: u8, quant: &[u8; 64]) -> Result<(), IoError> {
    let mut payload = Vec::with_capacity(65);
    payload.push(id);
    for &z in ZIGZAG.iter() {
        payload.push(quant[z]);
    }
    write_marker(w, 0xdb, &payload)
}

fn write_dht<W: Write>(w: &mut W, class_id: u8, bits: &[u8; 16], values: &[u8]) -> Result<(), IoError> {
    let mut payload = Vec::with_capacity(17 + values.len());
    payload.push(class_id);
    payload.extend_from_slice(bits);
    payload.extend_from_slice(values);
    write_marker(w, 0xc4, &payload)
}

/// Writes `img` as a baseline JPEG at `quality` (1..100). Grayscale uses one
/// component; RGB/RGBA use three (alpha dropped). 16-bit samples are reduced to
/// 8-bit by taking the high byte.
pub fn write<W: Write>(img: &Image, quality: u32, mut w: W) -> Result<(), IoError> {
    img.validate()?;
    if img.width == 0 || img.height == 0 {
        return Err(IoError::Format("image dimensions must be positive".into()));
    }
    if img.width > usize::from(u16::MAX) || img.height > usize::from(u16::MAX) {
        return Err(IoError::Format("jpeg: image dimensions exceed 65535".into()));
    }
    let quality = quality.clamp(1, 100);
    let (w8, h8, c) = (img.width, img.height, img.channels);
    let ncomp = if c == 1 { 1 } else { 3 };
    let shift = if img.maxval < 256 { 0 } else { 8 };
    let sample = |i: usize| (img.samples[i] >> shift) as u8;

    // Build component planes padded to a multiple of eight by edge replication.
    let pw = (w8 + 7) / 8 * 8;
    let ph = (h8 + 7) / 8 * 8;
    let mut planes: Vec<Vec<u8>> = vec![Vec::with_capacity(pw * ph); ncomp];
    for y in 0..ph {
        let sy = y.min(h8 - 1);
        for x in 0..pw {
            let sx = x.min(w8 - 1);
            let base = (sy * w8 + sx) * c;
            if ncomp == 1 {
                planes[0].push(sample(base));
            } else {
                let r = f64::from(sample(base));
                let g = f64::from(sample(base + 1));
                let b = f64::from(sample(base + 2));
                let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                let cb = 128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b;
                let cr = 128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b;
                planes[0].push(yy.round().clamp(0.0, 255.0) as u8);
                planes[1].push(cb.round().clamp(0.0, 255.0) as u8);
                planes[2].push(cr.round().clamp(0.0, 255.0) as u8);
            }
        }
    }

    let mut cos = [[0.0f64; 8]; 8];
    for x in 0..8 {
        for u in 0..8 {
            cos[x][u] = ((2 * x + 1) as f64 * u as f64 * std::f64::consts::PI / 16.0).cos();
        }
    }
    let qlum = scale_quant(&QUANT_LUMA, quality);
    let qchrom = scale_quant(&QUANT_CHROMA, quality);
    let dc_luma = Huffman::new(&DC_LUMA_BITS, &DC_LUMA_VALS);
    let ac_luma = Huffman::new(&AC_LUMA_BITS, &AC_LUMA_VALS);
    let dc_chroma = Huffman::new(&DC_CHROMA_BITS, &DC_CHROMA_VALS);
    let ac_chroma = Huffman::new(&AC_CHROMA_BITS, &AC_CHROMA_VALS);

    // Header.
    w.write_all(&[0xff, 0xd8])?;
    write_marker(&mut w, 0xe0, b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00")?;
    write_dqt(&mut w, 0, &qlum)?;
    if ncomp == 3 {
        write_dqt(&mut w, 1, &qchrom)?;
    }
    let mut sof = Vec::with_capacity(8 + 3 * ncomp);
    sof.push(8);
    sof.extend_from_slice(&(h8 as u16).to_be_bytes());
    sof.extend_from_slice(&(w8 as u16).to_be_bytes());
    sof.push(ncomp as u8);
    for comp in 0..ncomp {
        sof.push((comp + 1) as u8);
        sof.push(0x11);
        sof.push(if comp == 0 { 0 } else { 1 });
    }
    write_marker(&mut w, 0xc0, &sof)?;
    write_dht(&mut w, 0x00, &DC_LUMA_BITS, &DC_LUMA_VALS)?;
    write_dht(&mut w, 0x10, &AC_LUMA_BITS, &AC_LUMA_VALS)?;
    if ncomp == 3 {
        write_dht(&mut w, 0x01, &DC_CHROMA_BITS, &DC_CHROMA_VALS)?;
        write_dht(&mut w, 0x11, &AC_CHROMA_BITS, &AC_CHROMA_VALS)?;
    }
    let mut sos = Vec::with_capacity(6 + 2 * ncomp);
    sos.push(ncomp as u8);
    for comp in 0..ncomp {
        sos.push((comp + 1) as u8);
        sos.push(if comp == 0 { 0x00 } else { 0x11 });
    }
    sos.extend_from_slice(&[0x00, 0x3f, 0x00]);
    write_marker(&mut w, 0xda, &sos)?;

    // Entropy-coded scan.
    let mut bw = BitWriter::new(&mut w);
    let mut prev_dc = [0i32; 3];
    for my in (0..ph).step_by(8) {
        for mx in (0..pw).step_by(8) {
            for comp in 0..ncomp {
                let mut block = [0.0f64; 64];
                for by in 0..8 {
                    for bx in 0..8 {
                        block[by * 8 + bx] = f64::from(planes[comp][(my + by) * pw + (mx + bx)]) - 128.0;
                    }
                }
                fdct(&mut block, &cos);
                let q = if comp == 0 { &qlum } else { &qchrom };
                let mut zz = [0i32; 64];
                for i in 0..64 {
                    let z = ZIGZAG[i];
                    zz[i] = (block[z] / f64::from(q[z])).round() as i32;
                }
                let (dc_h, ac_h) = if comp == 0 { (&dc_luma, &ac_luma) } else { (&dc_chroma, &ac_chroma) };
                let diff = zz[0] - prev_dc[comp];
                prev_dc[comp] = zz[0];
                let (size, bits) = magnitude(diff);
                bw.put(dc_h.codes[size as usize], dc_h.sizes[size as usize])?;
                if size > 0 {
                    bw.put(bits, size)?;
                }
                let mut run = 0u8;
                for k in 1..64 {
                    let v = zz[k];
                    if v == 0 {
                        run += 1;
                        continue;
                    }
                    while run > 15 {
                        bw.put(ac_h.codes[0xf0], ac_h.sizes[0xf0])?;
                        run -= 16;
                    }
                    let (size, bits) = magnitude(v);
                    let sym = ((run << 4) | size) as usize;
                    bw.put(ac_h.codes[sym], ac_h.sizes[sym])?;
                    bw.put(bits, size)?;
                    run = 0;
                }
                if run > 0 {
                    bw.put(ac_h.codes[0x00], ac_h.sizes[0x00])?;
                }
            }
        }
    }
    bw.flush()?;
    w.write_all(&[0xff, 0xd9])?;
    Ok(())
}

/// Canonical Huffman decoder for JPEG (BITS counts + ordered values).
struct DecHuffman {
    counts: [u16; 17],
    symbols: Vec<u8>,
}

impl DecHuffman {
    fn new(bits: &[u8], values: &[u8]) -> DecHuffman {
        let mut counts = [0u16; 17];
        for (len, &b) in bits.iter().enumerate().take(16) {
            counts[len + 1] = b as u16;
        }
        DecHuffman { counts, symbols: values.to_vec() }
    }

    fn decode(&self, r: &mut ScanBits) -> Result<u8, IoError> {
        let mut code = 0i32;
        let mut first = 0i32;
        let mut index = 0i32;
        for len in 1..=16 {
            code |= r.bit()? as i32;
            let count = self.counts[len] as i32;
            if code >= first && code - first < count {
                let sym_idx = (index + (code - first)) as usize;
                return self.symbols.get(sym_idx).copied()
                    .ok_or_else(|| IoError::Format("jpeg: Huffman symbol out of range".into()));
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        Err(IoError::Format("jpeg: invalid Huffman code".into()))
    }
}

/// MSB-first bit reader over an un-stuffed entropy segment.
struct ScanBits<'a> {
    data: &'a [u8],
    pos: usize,
    bit: u32,
    cur: u8,
}

impl<'a> ScanBits<'a> {
    fn new(data: &'a [u8]) -> Self {
        ScanBits { data, pos: 0, bit: 0, cur: 0 }
    }

    fn bit(&mut self) -> Result<u8, IoError> {
        if self.bit == 0 {
            if self.pos >= self.data.len() {
                return Err(IoError::Format("jpeg: entropy data exhausted".into()));
            }
            self.cur = self.data[self.pos];
            self.pos += 1;
            self.bit = 8;
        }
        self.bit -= 1;
        Ok((self.cur >> self.bit) & 1)
    }

    fn receive(&mut self, n: u32) -> Result<u32, IoError> {
        let mut v = 0u32;
        for _ in 0..n {
            v = (v << 1) | self.bit()? as u32;
        }
        Ok(v)
    }
}

fn extend(v: u32, n: u32) -> Result<i32, IoError> {
    if n == 0 {
        return Ok(0);
    }
    if n > 15 {
        return Err(IoError::Format("jpeg: invalid coefficient bit size".into()));
    }
    let vt = v as i32;
    Ok(if vt < (1 << (n - 1)) {
        vt - (1 << n) + 1
    } else {
        vt
    })
}

/// Separable inverse 8x8 DCT-II, mirroring `fdct`.
fn idct(block: &mut [f64; 64], cos: &[[f64; 8]; 8]) {
    let mut tmp = [0.0f64; 64];
    for y in 0..8 {
        for u in 0..8 {
            let mut s = 0.0;
            for v in 0..8 {
                let cv = if v == 0 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 };
                s += cv * block[v * 8 + u] * cos[y][v];
            }
            tmp[y * 8 + u] = 0.5 * s;
        }
    }
    for y in 0..8 {
        for x in 0..8 {
            let mut s = 0.0;
            for u in 0..8 {
                let cu = if u == 0 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 };
                s += cu * tmp[y * 8 + u] * cos[x][u];
            }
            block[y * 8 + x] = 0.5 * s;
        }
    }
}

struct Component {
    id: u8,
    h: usize,
    v: usize,
    tq: usize,
}

/// Splits the entropy-coded scan into segments at restart markers, removing
/// byte stuffing (0xFF 0x00 -> 0xFF). Returns the segments and the byte offset
/// just past the scan (the next marker).
fn scan_segments(buf: &[u8], start: usize) -> (Vec<Vec<u8>>, usize) {
    let mut segments = Vec::new();
    let mut cur = Vec::new();
    let mut p = start;
    while p < buf.len() {
        let b = buf[p];
        if b != 0xff {
            cur.push(b);
            p += 1;
            continue;
        }
        if p + 1 >= buf.len() {
            p += 1;
            break;
        }
        let m = buf[p + 1];
        match m {
            0x00 => {
                cur.push(0xff);
                p += 2;
            }
            0xd0..=0xd7 => {
                segments.push(std::mem::take(&mut cur));
                p += 2;
            }
            0xff => p += 1,
            _ => break,
        }
    }
    segments.push(cur);
    (segments, p)
}

/// Reads a baseline sequential JPEG (SOF0) into an image. Grayscale yields one
/// channel; three components yield RGB (YCbCr converted). Supports 1x1, 2x1,
/// 1x2 and 2x2 chroma sampling and restart intervals. Progressive and arithmetic
/// coding are rejected.
pub fn read<R: std::io::BufRead>(mut r: R) -> Result<Image, IoError> {
    let mut buf = Vec::new();
    r.read_to_end(&mut buf)?;
    if buf.len() < 4 || buf[0] != 0xff || buf[1] != 0xd8 {
        return Err(IoError::Format("jpeg: missing SOI".into()));
    }
    let mut quant: [Option<[u8; 64]>; 4] = [None; 4];
    let mut dc: [Option<DecHuffman>; 4] = [None, None, None, None];
    let mut ac: [Option<DecHuffman>; 4] = [None, None, None, None];
    let mut comps: Vec<Component> = Vec::new();
    let (mut width, mut height) = (0usize, 0usize);
    let mut restart = 0usize;
    let mut p = 2usize;
    let mut scan_planes: Option<(Vec<Vec<u8>>, Vec<(usize, usize)>, usize, usize)> = None;
    let mut any_scan = false;

    while p + 1 < buf.len() {
        if buf[p] != 0xff {
            p += 1;
            continue;
        }
        let marker = buf[p + 1];
        p += 2;
        match marker {
            0xd8 | 0x01 | 0xd0..=0xd7 => continue,
            0xd9 => break,
            0xda => {
                if comps.is_empty() || width == 0 || height == 0 {
                    return Err(IoError::Format("jpeg: scan before frame header".into()));
                }
                let state = scan_planes.get_or_insert_with(|| {
                    let hmax = comps.iter().map(|c| c.h).max().unwrap();
                    let vmax = comps.iter().map(|c| c.v).max().unwrap();
                    let mcu_x = (width + 8 * hmax - 1) / (8 * hmax);
                    let mcu_y = (height + 8 * vmax - 1) / (8 * vmax);
                    let mut planes = Vec::with_capacity(comps.len());
                    let mut dims = Vec::with_capacity(comps.len());
                    for c in &comps {
                        let bw = mcu_x * c.h * 8;
                        let bh = mcu_y * c.v * 8;
                        planes.push(vec![0u8; bw * bh]);
                        dims.push((bw, bh));
                    }
                    (planes, dims, hmax, vmax)
                });
                let end = decode_scan(
                    &buf, p, &quant, &dc, &ac, &comps, width, height, restart,
                    &mut state.0, &state.1, state.2, state.3,
                )?;
                any_scan = true;
                p = end;
            }
            0xdd => {
                if p + 4 > buf.len() {
                    return Err(IoError::Format("jpeg: truncated DRI".into()));
                }
                let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
                if len < 4 || p + len > buf.len() {
                    return Err(IoError::Format("jpeg: invalid DRI length".into()));
                }
                restart = u16::from_be_bytes([buf[p + 2], buf[p + 3]]) as usize;
                p += len;
            }
            0xdb => {
                if p + 2 > buf.len() {
                    return Err(IoError::Format("jpeg: truncated DQT".into()));
                }
                let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
                let end = p + len;
                if len < 2 || end > buf.len() {
                    return Err(IoError::Format("jpeg: truncated DQT".into()));
                }
                let mut q = p + 2;
                while q < end {
                    if q + 65 > end {
                        return Err(IoError::Format("jpeg: truncated quant table".into()));
                    }
                    let pq = buf[q];
                    let tq = (pq & 0x0f) as usize;
                    if pq >> 4 != 0 || tq >= 4 {
                        return Err(IoError::Format("jpeg: unsupported quant table".into()));
                    }
                    let mut table = [0u8; 64];
                    for (k, &z) in ZIGZAG.iter().enumerate() {
                        table[z] = buf[q + 1 + k];
                    }
                    quant[tq] = Some(table);
                    q += 65;
                }
                p = end;
            }
            0xc4 => {
                if p + 2 > buf.len() {
                    return Err(IoError::Format("jpeg: truncated DHT".into()));
                }
                let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
                let end = p + len;
                if len < 2 || end > buf.len() {
                    return Err(IoError::Format("jpeg: truncated DHT".into()));
                }
                let mut q = p + 2;
                while q < end {
                    if q + 17 > end {
                        return Err(IoError::Format("jpeg: truncated Huffman table".into()));
                    }
                    let tc = buf[q];
                    let class = (tc >> 4) as usize;
                    let id = (tc & 0x0f) as usize;
                    if class > 1 || id >= 4 {
                        return Err(IoError::Format("jpeg: unsupported Huffman table".into()));
                    }
                    let bits = &buf[q + 1..q + 17];
                    let total: usize = bits.iter().map(|&b| b as usize).sum();
                    if q + 17 + total > end {
                        return Err(IoError::Format("jpeg: truncated Huffman values".into()));
                    }
                    let values = &buf[q + 17..q + 17 + total];
                    let table = DecHuffman::new(bits, values);
                    if class == 0 {
                        dc[id] = Some(table);
                    } else {
                        ac[id] = Some(table);
                    }
                    q += 17 + total;
                }
                p = end;
            }
            0xc0 => {
                if p + 8 > buf.len() {
                    return Err(IoError::Format("jpeg: truncated SOF".into()));
                }
                let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
                if len < 8 || p + len > buf.len() {
                    return Err(IoError::Format("jpeg: invalid SOF length".into()));
                }
                if buf[p + 2] != 8 {
                    return Err(IoError::Format("jpeg: only 8-bit precision supported".into()));
                }
                height = u16::from_be_bytes([buf[p + 3], buf[p + 4]]) as usize;
                width = u16::from_be_bytes([buf[p + 5], buf[p + 6]]) as usize;
                let n = buf[p + 7] as usize;
                if n != 1 && n != 3 {
                    return Err(IoError::Format("jpeg: only 1 or 3 components supported".into()));
                }
                if p + 8 + 3 * n > buf.len() || len < 8 + 3 * n {
                    return Err(IoError::Format("jpeg: truncated SOF components".into()));
                }
                comps.clear();
                for i in 0..n {
                    let o = p + 8 + 3 * i;
                    let hv = buf[o + 1];
                    let (h, v) = ((hv >> 4) as usize, (hv & 0x0f) as usize);
                    let tq = buf[o + 2] as usize;
                    if h == 0 || v == 0 || h > 2 || v > 2 || tq >= 4 {
                        return Err(IoError::Format("jpeg: unsupported sampling factor or quant selector".into()));
                    }
                    comps.push(Component { id: buf[o], h, v, tq });
                }
                scan_planes = None;
                p += len;
            }
            0xc1..=0xcf => {
                if marker == 0xc4 || marker == 0xc8 || marker == 0xcc {
                    if p + 2 > buf.len() {
                        return Err(IoError::Format("jpeg: truncated marker length".into()));
                    }
                    let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
                    if len < 2 || p + len > buf.len() {
                        return Err(IoError::Format("jpeg: invalid marker length".into()));
                    }
                    p += len;
                } else {
                    return Err(IoError::Format("jpeg: only baseline sequential supported".into()));
                }
            }
            _ => {
                if p + 2 > buf.len() {
                    break;
                }
                let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
                if len < 2 || p + len > buf.len() {
                    break;
                }
                p += len;
            }
        }
    }
    if !any_scan {
        return Err(IoError::Format("jpeg: no scan decoded".into()));
    }
    let (planes, dims, hmax, vmax) = scan_planes.ok_or_else(|| IoError::Format("jpeg: no scan decoded".into()))?;
    assemble_image(&comps, &planes, &dims, width, height, hmax, vmax)
}

#[allow(clippy::too_many_arguments)]
fn decode_scan(
    buf: &[u8],
    p: usize,
    quant: &[Option<[u8; 64]>; 4],
    dc: &[Option<DecHuffman>; 4],
    ac: &[Option<DecHuffman>; 4],
    comps: &[Component],
    width: usize,
    height: usize,
    restart: usize,
    planes: &mut [Vec<u8>],
    dims: &[(usize, usize)],
    hmax: usize,
    vmax: usize,
) -> Result<usize, IoError> {
    if comps.is_empty() || width == 0 || height == 0 {
        return Err(IoError::Format("jpeg: scan before frame header".into()));
    }
    if p + 3 > buf.len() {
        return Err(IoError::Format("jpeg: truncated SOS".into()));
    }
    let len = u16::from_be_bytes([buf[p], buf[p + 1]]) as usize;
    let ns = buf[p + 2] as usize;
    if len < 3 + 2 * ns || p + 3 + 2 * ns > buf.len() || p + len > buf.len() {
        return Err(IoError::Format("jpeg: truncated SOS".into()));
    }
    let mut sel = Vec::new();
    for i in 0..ns {
        let id = buf[p + 3 + 2 * i];
        let tabs = buf[p + 4 + 2 * i];
        let ci = comps.iter().position(|c| c.id == id).ok_or_else(|| IoError::Format("jpeg: unknown scan component".into()))?;
        let dci = (tabs >> 4) as usize;
        let aci = (tabs & 0x0f) as usize;
        if dci >= 4 || aci >= 4 {
            return Err(IoError::Format("jpeg: invalid Huffman table selector".into()));
        }
        sel.push((ci, dci, aci));
    }
    let scan_start = p + len;
    let (segments, end) = scan_segments(buf, scan_start);

    // Non-interleaved scans (ns == 1) use the component's own block grid without hmax/vmax MCU grouping.
    let single = sel.len() == 1;
    let (mcu_x, mcu_y) = if single {
        let c = &comps[sel[0].0];
        let cw = (width * c.h + hmax - 1) / hmax;
        let ch = (height * c.v + vmax - 1) / vmax;
        ((cw + 7) / 8, (ch + 7) / 8)
    } else {
        ((width + 8 * hmax - 1) / (8 * hmax), (height + 8 * vmax - 1) / (8 * vmax))
    };
    let mcu_total = mcu_x * mcu_y;

    let mut cos = [[0.0f64; 8]; 8];
    for x in 0..8 {
        for u in 0..8 {
            cos[x][u] = ((2 * x + 1) as f64 * u as f64 * std::f64::consts::PI / 16.0).cos();
        }
    }

    let mut mcu_done = 0usize;
    for seg in &segments {
        if mcu_done >= mcu_total {
            break;
        }
        let mut br = ScanBits::new(seg);
        let mut prev_dc = [0i32; 4];
        let limit = if restart > 0 { restart } else { mcu_total };
        let mut in_seg = 0usize;
        while mcu_done < mcu_total && in_seg < limit {
            let mx = mcu_done % mcu_x;
            let my = mcu_done / mcu_x;
            for &(ci, dci, aci) in &sel {
                let c = &comps[ci];
                let q = quant[c.tq].ok_or_else(|| IoError::Format("jpeg: missing quant table".into()))?;
                let dch = dc[dci].as_ref().ok_or_else(|| IoError::Format("jpeg: missing DC table".into()))?;
                let ach = ac[aci].as_ref().ok_or_else(|| IoError::Format("jpeg: missing AC table".into()))?;
                let (v_rep, h_rep) = if single { (1, 1) } else { (c.v, c.h) };
                for vv in 0..v_rep {
                    for hh in 0..h_rep {
                        let mut zz = [0i32; 64];
                        let size = dch.decode(&mut br)?;
                        let diff = extend(br.receive(size as u32)?, size as u32)?;
                        prev_dc[ci] += diff;
                        zz[0] = prev_dc[ci];
                        let mut k = 1usize;
                        while k < 64 {
                            let sym = ach.decode(&mut br)?;
                            if sym == 0 {
                                break;
                            }
                            if sym == 0xf0 {
                                k += 16;
                                continue;
                            }
                            let run = (sym >> 4) as usize;
                            let sz = (sym & 0x0f) as u32;
                            k += run;
                            if k > 63 {
                                break;
                            }
                            zz[k] = extend(br.receive(sz)?, sz)?;
                            k += 1;
                        }
                        let mut block = [0.0f64; 64];
                        for (i, &z) in ZIGZAG.iter().enumerate() {
                            block[z] = (zz[i] * q[z] as i32) as f64;
                        }
                        idct(&mut block, &cos);
                        let bx = if single { mx * 8 } else { (mx * c.h + hh) * 8 };
                        let by = if single { my * 8 } else { (my * c.v + vv) * 8 };
                        let (bw, bh) = dims[ci];
                        if bx + 8 <= bw && by + 8 <= bh {
                            for y in 0..8 {
                                for x in 0..8 {
                                    let v = (block[y * 8 + x] + 128.0).round().clamp(0.0, 255.0) as u8;
                                    planes[ci][(by + y) * bw + (bx + x)] = v;
                                }
                            }
                        }
                    }
                }
            }
            mcu_done += 1;
            in_seg += 1;
        }
    }
    Ok(end)
}

fn assemble_image(
    comps: &[Component],
    planes: &[Vec<u8>],
    dims: &[(usize, usize)],
    width: usize,
    height: usize,
    hmax: usize,
    vmax: usize,
) -> Result<Image, IoError> {
    let ncomp = comps.len();
    let channels = if ncomp == 1 { 1 } else { 3 };
    let total_samples = width
        .checked_mul(height)
        .and_then(|n| n.checked_mul(channels))
        .ok_or_else(|| IoError::Format("jpeg: image dimensions overflow".into()))?;
    let mut full: Vec<Vec<u8>> = Vec::with_capacity(ncomp);
    for (ci, c) in comps.iter().enumerate() {
        let (bw, _) = dims[ci];
        let cw = ((width * c.h + hmax - 1) / hmax).max(1);
        let ch = ((height * c.v + vmax - 1) / vmax).max(1);
        let mut plane = vec![0u8; width * height];
        for y in 0..height {
            let sy = (y * c.v / vmax).min(ch - 1);
            for x in 0..width {
                let sx = (x * c.h / hmax).min(cw - 1);
                plane[y * width + x] = planes[ci][sy * bw + sx];
            }
        }
        full.push(plane);
    }
    let mut samples = Vec::with_capacity(total_samples);
    for i in 0..width * height {
        if ncomp == 1 {
            samples.push(full[0][i] as u16);
        } else {
            let y = full[0][i] as f64;
            let cb = full[1][i] as f64 - 128.0;
            let cr = full[2][i] as f64 - 128.0;
            let r = y + 1.402 * cr;
            let g = y - 0.344136 * cb - 0.714136 * cr;
            let b = y + 1.772 * cb;
            samples.push(r.round().clamp(0.0, 255.0) as u16);
            samples.push(g.round().clamp(0.0, 255.0) as u16);
            samples.push(b.round().clamp(0.0, 255.0) as u16);
        }
    }
    Ok(Image { width, height, channels, maxval: 255, samples })
}

#[cfg(test)]
mod tests {
    use super::*;
    use zune_jpeg::zune_core::colorspace::ColorSpace;
    use zune_jpeg::zune_core::options::DecoderOptions;
    use zune_jpeg::JpegDecoder;

    fn solid(w: usize, h: usize, c: usize, fill: &[u16]) -> Image {
        let mut img = Image::new(w, h, c, 255);
        for px in img.samples.chunks_mut(c) {
            px.copy_from_slice(fill);
        }
        img
    }

    fn decode_rgb(bytes: &[u8]) -> (usize, usize, Vec<u8>) {
        let mut dec =
            JpegDecoder::new_with_options(bytes, DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB));
        let out = dec.decode().expect("decode");
        let info = dec.info().expect("info");
        (usize::from(info.width), usize::from(info.height), out)
    }

    fn encode(img: &Image, quality: u32) -> Vec<u8> {
        let mut out = Vec::new();
        write(img, quality, &mut out).expect("encode");
        assert_eq!(&out[..2], &[0xff, 0xd8]);
        assert_eq!(&out[out.len() - 2..], &[0xff, 0xd9]);
        out
    }

    #[test]
    fn gray_solid_round_trip() {
        let img = solid(16, 16, 1, &[128]);
        let bytes = encode(&img, 90);
        let (w, h, out) = decode_rgb(&bytes);
        assert_eq!((w, h), (16, 16));
        // a monochrome JPEG decodes to one or three channels; all samples are ~128
        assert!(out.len() == w * h || out.len() == w * h * 3, "len {}", out.len());
        for &b in &out {
            assert!((i32::from(b) - 128).abs() <= 2, "{b}");
        }
    }

    #[test]
    fn rgb_solid_round_trip() {
        let img = solid(24, 8, 3, &[200, 100, 50]);
        let bytes = encode(&img, 95);
        let (w, h, rgb) = decode_rgb(&bytes);
        assert_eq!((w, h), (24, 8));
        for px in rgb.chunks(3) {
            assert!((i32::from(px[0]) - 200).abs() <= 3, "r {}", px[0]);
            assert!((i32::from(px[1]) - 100).abs() <= 3, "g {}", px[1]);
            assert!((i32::from(px[2]) - 50).abs() <= 3, "b {}", px[2]);
        }
    }

    #[test]
    fn rgb_gradient_round_trip() {
        let (w, h) = (32, 16);
        let mut img = Image::new(w, h, 3, 255);
        for y in 0..h {
            for x in 0..w {
                let i = (y * w + x) * 3;
                img.samples[i] = (x * 255 / (w - 1)) as u16;
                img.samples[i + 1] = (y * 255 / (h - 1)) as u16;
                img.samples[i + 2] = 128;
            }
        }
        let bytes = encode(&img, 90);
        let (dw, dh, rgb) = decode_rgb(&bytes);
        assert_eq!((dw, dh), (w, h));
        let mut max_err = 0i32;
        for y in 0..h {
            for x in 0..w {
                let i = (y * w + x) * 3;
                for k in 0..3 {
                    let e = (i32::from(rgb[i + k]) - i32::from(img.samples[i + k])).abs();
                    max_err = max_err.max(e);
                }
            }
        }
        assert!(max_err <= 8, "max err {max_err}");
    }

    #[test]
    fn non_multiple_of_eight_dimensions() {
        let img = solid(13, 9, 3, &[10, 200, 30]);
        let bytes = encode(&img, 90);
        let (w, h, rgb) = decode_rgb(&bytes);
        assert_eq!((w, h), (13, 9));
        assert_eq!(rgb.len(), 13 * 9 * 3);
        for px in rgb.chunks(3) {
            assert!((i32::from(px[0]) - 10).abs() <= 3);
            assert!((i32::from(px[1]) - 200).abs() <= 3);
            assert!((i32::from(px[2]) - 30).abs() <= 3);
        }
    }

    #[test]
    fn rgba_drops_alpha() {
        let img = solid(8, 8, 4, &[255, 0, 0, 128]);
        let bytes = encode(&img, 95);
        let (w, h, rgb) = decode_rgb(&bytes);
        assert_eq!((w, h), (8, 8));
        assert_eq!(rgb.len(), 8 * 8 * 3);
        for px in rgb.chunks(3) {
            assert!(px[0] > 250 && px[1] < 5 && px[2] < 5, "{px:?}");
        }
    }

    #[test]
    fn quality_changes_size() {
        let mut img = Image::new(32, 32, 3, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = ((i * 37) % 256) as u16;
        }
        let low = encode(&img, 20);
        let high = encode(&img, 95);
        assert!(low.len() < high.len(), "low {} high {}", low.len(), high.len());
        let (_, _, rgb) = decode_rgb(&high);
        assert_eq!(rgb.len(), 32 * 32 * 3);
    }

    #[test]
    fn rejects_empty_image() {
        let img = Image::new(0, 4, 3, 255);
        let mut out = Vec::new();
        assert!(write(&img, 90, &mut out).is_err());
    }

    #[test]
    fn decode_gray_round_trip() {
        let img = solid(16, 16, 1, &[128]);
        let bytes = encode(&img, 90);
        let out = read(std::io::Cursor::new(&bytes)).expect("decode");
        assert_eq!((out.width, out.height, out.channels), (16, 16, 1));
        for &s in &out.samples {
            assert!((i32::from(s) - 128).abs() <= 2, "{s}");
        }
    }

    #[test]
    fn decode_rgb_round_trip() {
        let (w, h) = (32, 16);
        let mut img = Image::new(w, h, 3, 255);
        for y in 0..h {
            for x in 0..w {
                let i = (y * w + x) * 3;
                img.samples[i] = (x * 255 / (w - 1)) as u16;
                img.samples[i + 1] = (y * 255 / (h - 1)) as u16;
                img.samples[i + 2] = 128;
            }
        }
        let bytes = encode(&img, 90);
        let out = read(std::io::Cursor::new(&bytes)).expect("decode");
        assert_eq!((out.width, out.height, out.channels), (w, h, 3));
        let mut max_err = 0i32;
        for (a, b) in out.samples.iter().zip(&img.samples) {
            max_err = max_err.max((i32::from(*a) - i32::from(*b)).abs());
        }
        assert!(max_err <= 8, "max err {max_err}");
    }

    #[test]
    fn decode_matches_reference() {
        let mut img = Image::new(24, 24, 3, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = ((i * 53 + 17) % 256) as u16;
        }
        let bytes = encode(&img, 92);
        let out = read(std::io::Cursor::new(&bytes)).expect("decode");
        let (w, h, rgb) = decode_rgb(&bytes);
        assert_eq!((out.width, out.height), (w, h));
        assert_eq!(out.samples.len(), rgb.len());
        let mut max_err = 0i32;
        for (a, b) in out.samples.iter().zip(&rgb) {
            max_err = max_err.max((i32::from(*a) - i32::from(*b)).abs());
        }
        assert!(max_err <= 4, "max err vs reference {max_err}");
    }

    #[test]
    fn decode_non_multiple_of_eight() {
        let img = solid(13, 9, 3, &[10, 200, 30]);
        let bytes = encode(&img, 90);
        let out = read(std::io::Cursor::new(&bytes)).expect("decode");
        assert_eq!((out.width, out.height, out.channels), (13, 9, 3));
        for px in out.samples.chunks(3) {
            assert!((i32::from(px[0]) - 10).abs() <= 3);
            assert!((i32::from(px[1]) - 200).abs() <= 3);
            assert!((i32::from(px[2]) - 30).abs() <= 3);
        }
    }

    #[test]
    fn decode_rejects_bad_signature() {
        assert!(read(std::io::Cursor::new(&[0u8; 8])).is_err());
        let img = solid(8, 8, 1, &[100]);
        let mut bytes = encode(&img, 90);
        bytes[1] = 0x00;
        assert!(read(std::io::Cursor::new(&bytes)).is_err());
    }

    #[test]
    fn decode_rejects_truncation() {
        let img = solid(16, 16, 3, &[40, 80, 120]);
        let bytes = encode(&img, 90);
        let cut = &bytes[..bytes.len() / 2];
        assert!(read(std::io::Cursor::new(cut)).is_err());
    }
}
