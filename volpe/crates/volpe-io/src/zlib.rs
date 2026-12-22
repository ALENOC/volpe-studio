//! Hand-rolled zlib (RFC 1950) and DEFLATE (RFC 1951) for PNG texture IO.
//!
//! `inflate` decodes any conforming stream (stored, fixed and dynamic Huffman
//! blocks). `deflate` encodes with fixed Huffman codes and a greedy LZ77 match
//! finder. `crc32` and `adler32` are the PNG chunk and zlib trailer checksums.
//! No external dependencies.

use crate::IoError;

const MAX_INFLATE_BYTES: usize = 256 * 1024 * 1024;

fn crc_table() -> &'static [u32; 256] {
    static TABLE: std::sync::OnceLock<[u32; 256]> = std::sync::OnceLock::new();
    TABLE.get_or_init(|| {
        let mut table = [0u32; 256];
        for (n, e) in table.iter_mut().enumerate() {
            let mut c = n as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 { 0xedb8_8320 ^ (c >> 1) } else { c >> 1 };
            }
            *e = c;
        }
        table
    })
}

/// CRC-32 (IEEE, reflected) used by PNG chunks.
pub fn crc32(data: &[u8]) -> u32 {
    let table = crc_table();
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc = table[((crc ^ b as u32) & 0xff) as usize] ^ (crc >> 8);
    }
    crc ^ 0xffff_ffff
}

/// Adler-32 checksum used by the zlib trailer.
pub fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &byte in data {
        a = (a + byte as u32) % 65521;
        b = (b + a) % 65521;
    }
    (b << 16) | a
}

/// LSB-first bit reader over a byte slice.
struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
    bit: u32,
    cur: u8,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        BitReader { data, pos: 0, bit: 0, cur: 0 }
    }

    fn byte(&mut self) -> Result<u8, IoError> {
        let b = *self.data.get(self.pos).ok_or_else(|| IoError::Format("zlib: unexpected end".into()))?;
        self.pos += 1;
        Ok(b)
    }

    fn bits(&mut self, n: u32) -> Result<u32, IoError> {
        let mut v = 0u32;
        for i in 0..n {
            if self.bit == 0 {
                self.cur = self.byte()?;
                self.bit = 8;
            }
            v |= (((self.cur >> (8 - self.bit)) & 1) as u32) << i;
            self.bit -= 1;
        }
        Ok(v)
    }

    fn align(&mut self) {
        self.bit = 0;
    }
}

/// Canonical Huffman decoder built from code lengths (RFC 1951 section 3.2.2).
struct Huffman {
    counts: [u16; 16],
    symbols: Vec<u16>,
}

impl Huffman {
    fn new(lengths: &[u8]) -> Huffman {
        let mut counts = [0u16; 16];
        for &l in lengths {
            counts[l as usize] += 1;
        }
        counts[0] = 0;
        let mut offsets = [0u16; 16];
        for i in 1..16 {
            offsets[i] = offsets[i - 1] + counts[i - 1];
        }
        let mut symbols = vec![0u16; lengths.iter().filter(|&&l| l != 0).count()];
        for (sym, &l) in lengths.iter().enumerate() {
            if l != 0 {
                symbols[offsets[l as usize] as usize] = sym as u16;
                offsets[l as usize] += 1;
            }
        }
        Huffman { counts, symbols }
    }

    fn decode(&self, r: &mut BitReader) -> Result<u16, IoError> {
        let mut code = 0i32;
        let mut first = 0i32;
        let mut index = 0i32;
        for len in 1..16 {
            code |= r.bits(1)? as i32;
            let count = self.counts[len] as i32;
            if code >= first && code - first < count {
                let sym_idx = (index + (code - first)) as usize;
                return self.symbols.get(sym_idx).copied()
                    .ok_or_else(|| IoError::Format("zlib: Huffman symbol out of range".into()));
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        Err(IoError::Format("zlib: invalid Huffman code".into()))
    }
}

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

fn fixed_lit() -> Huffman {
    let mut lengths = [0u8; 288];
    for (i, l) in lengths.iter_mut().enumerate() {
        *l = if i < 144 {
            8
        } else if i < 256 {
            9
        } else if i < 280 {
            7
        } else {
            8
        };
    }
    Huffman::new(&lengths)
}

fn fixed_dist() -> Huffman {
    Huffman::new(&[5u8; 30])
}

/// Inflates a zlib stream (RFC 1950 wrapper around DEFLATE).
pub fn inflate(data: &[u8]) -> Result<Vec<u8>, IoError> {
    if data.len() < 6 {
        return Err(IoError::Format("zlib: stream too short".into()));
    }
    let cmf = data[0];
    let flg = data[1];
    if cmf & 0x0f != 8 || ((cmf as u16) << 8 | flg as u16) % 31 != 0 {
        return Err(IoError::Format("zlib: bad header".into()));
    }
    if flg & 0x20 != 0 {
        return Err(IoError::Format("zlib: preset dictionary unsupported".into()));
    }
    let mut r = BitReader::new(&data[2..]);
    let out = inflate_blocks(&mut r, MAX_INFLATE_BYTES)?;
    r.align();
    let mut sum = 0u32;
    for _ in 0..4 {
        sum = (sum << 8) | r.byte()? as u32;
    }
    if sum != adler32(&out) {
        return Err(IoError::Format("zlib: adler32 mismatch".into()));
    }
    Ok(out)
}

/// Inflates a bare DEFLATE stream of at most `limit` output bytes.
pub fn inflate_raw(data: &[u8], limit: usize) -> Result<Vec<u8>, IoError> {
    inflate_blocks(&mut BitReader::new(data), limit)
}

fn inflate_blocks(r: &mut BitReader, limit: usize) -> Result<Vec<u8>, IoError> {
    let mut out: Vec<u8> = Vec::new();
    loop {
        let final_block = r.bits(1)?;
        let kind = r.bits(2)?;
        match kind {
            0 => {
                r.align();
                let len = r.byte()? as usize | ((r.byte()? as usize) << 8);
                let nlen = r.byte()? as usize | ((r.byte()? as usize) << 8);
                if len != (!nlen & 0xffff) {
                    return Err(IoError::Format("zlib: stored block length mismatch".into()));
                }
                if out.len() + len > limit {
                    return Err(IoError::Format("zlib: output exceeds safety limit".into()));
                }
                for _ in 0..len {
                    out.push(r.byte()?);
                }
            }
            1 => {
                let (lit, dist) = (fixed_lit(), fixed_dist());
                inflate_block(r, &lit, &dist, &mut out, limit)?;
            }
            2 => {
                let (lit, dist) = dynamic_tables(r)?;
                inflate_block(r, &lit, &dist, &mut out, limit)?;
            }
            _ => return Err(IoError::Format("zlib: reserved block type".into())),
        }
        if final_block == 1 {
            break;
        }
    }
    Ok(out)
}

fn inflate_block(r: &mut BitReader, lit: &Huffman, dist: &Huffman, out: &mut Vec<u8>, limit: usize) -> Result<(), IoError> {
    loop {
        let sym = lit.decode(r)?;
        if sym < 256 {
            if out.len() >= limit {
                return Err(IoError::Format("zlib: output exceeds safety limit".into()));
            }
            out.push(sym as u8);
        } else if sym == 256 {
            return Ok(());
        } else {
            let li = (sym - 257) as usize;
            if li >= 29 {
                return Err(IoError::Format("zlib: invalid length symbol".into()));
            }
            let length = LEN_BASE[li] as usize + r.bits(LEN_EXTRA[li] as u32)? as usize;
            let ds = dist.decode(r)? as usize;
            if ds >= 30 {
                return Err(IoError::Format("zlib: invalid distance symbol".into()));
            }
            let distance = DIST_BASE[ds] as usize + r.bits(DIST_EXTRA[ds] as u32)? as usize;
            if distance > out.len() {
                return Err(IoError::Format("zlib: distance too far back".into()));
            }
            if out.len().saturating_add(length) > limit {
                return Err(IoError::Format("zlib: output exceeds safety limit".into()));
            }
            let start = out.len() - distance;
            for i in 0..length {
                let b = out[start + i];
                out.push(b);
            }
        }
    }
}

fn dynamic_tables(r: &mut BitReader) -> Result<(Huffman, Huffman), IoError> {
    let hlit = r.bits(5)? as usize + 257;
    let hdist = r.bits(5)? as usize + 1;
    let hclen = r.bits(4)? as usize + 4;
    const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
    let mut cl_lengths = [0u8; 19];
    for &idx in ORDER.iter().take(hclen) {
        cl_lengths[idx] = r.bits(3)? as u8;
    }
    let cl = Huffman::new(&cl_lengths);
    let mut lengths = vec![0u8; hlit + hdist];
    let mut i = 0;
    while i < lengths.len() {
        let sym = cl.decode(r)?;
        match sym {
            0..=15 => {
                lengths[i] = sym as u8;
                i += 1;
            }
            16 => {
                if i == 0 {
                    return Err(IoError::Format("zlib: repeat with no previous length".into()));
                }
                let prev = lengths[i - 1];
                let n = 3 + r.bits(2)? as usize;
                for _ in 0..n {
                    if i >= lengths.len() {
                        return Err(IoError::Format("zlib: length overflow".into()));
                    }
                    lengths[i] = prev;
                    i += 1;
                }
            }
            17 => {
                let n = 3 + r.bits(3)? as usize;
                i += n;
            }
            18 => {
                let n = 11 + r.bits(7)? as usize;
                i += n;
            }
            _ => return Err(IoError::Format("zlib: invalid code-length symbol".into())),
        }
    }
    if i > lengths.len() {
        return Err(IoError::Format("zlib: length overflow".into()));
    }
    Ok((Huffman::new(&lengths[..hlit]), Huffman::new(&lengths[hlit..])))
}

/// LSB-first bit writer accumulating into bytes.
struct BitWriter {
    out: Vec<u8>,
    cur: u8,
    bit: u32,
}

impl BitWriter {
    fn new() -> Self {
        BitWriter { out: Vec::new(), cur: 0, bit: 0 }
    }

    /// Writes `n` bits of `v`, least-significant bit first.
    fn bits(&mut self, v: u32, n: u32) {
        for i in 0..n {
            self.cur |= (((v >> i) & 1) as u8) << self.bit;
            self.bit += 1;
            if self.bit == 8 {
                self.out.push(self.cur);
                self.cur = 0;
                self.bit = 0;
            }
        }
    }

    /// Writes a Huffman code most-significant bit first.
    fn code(&mut self, v: u32, n: u32) {
        for i in (0..n).rev() {
            self.bits((v >> i) & 1, 1);
        }
    }

    fn finish(mut self) -> Vec<u8> {
        if self.bit > 0 {
            self.out.push(self.cur);
        }
        self.out
    }
}

/// Fixed-Huffman literal/length code for a symbol (value, bit length).
fn lit_code(sym: u16) -> (u32, u32) {
    match sym {
        0..=143 => (0x30 + sym as u32, 8),
        144..=255 => (0x190 + (sym as u32 - 144), 9),
        256..=279 => (sym as u32 - 256, 7),
        _ => (0xc0 + (sym as u32 - 280), 8),
    }
}

fn length_symbol(len: usize) -> (u16, u32, u32) {
    let mut i = 28;
    while i > 0 && LEN_BASE[i] as usize > len {
        i -= 1;
    }
    (257 + i as u16, (len - LEN_BASE[i] as usize) as u32, LEN_EXTRA[i] as u32)
}

fn distance_symbol(dist: usize) -> (u16, u32, u32) {
    let mut i = 29;
    while i > 0 && DIST_BASE[i] as usize > dist {
        i -= 1;
    }
    (i as u16, (dist - DIST_BASE[i] as usize) as u32, DIST_EXTRA[i] as u32)
}

/// Deflates `data` into a zlib stream using fixed Huffman codes and greedy LZ77.
pub fn deflate(data: &[u8]) -> Vec<u8> {
    let mut body = BitWriter::new();
    body.bits(1, 1); // final block
    body.bits(1, 2); // fixed Huffman

    const WINDOW: usize = 32768;
    const MIN_MATCH: usize = 3;
    const MAX_MATCH: usize = 258;
    let mut head = vec![-1i32; 1 << 15];
    let mut prev = vec![-1i32; data.len().max(1)];
    let hash = |d: &[u8], p: usize| -> usize {
        ((d[p] as usize) << 10 ^ (d[p + 1] as usize) << 5 ^ (d[p + 2] as usize)) & 0x7fff
    };

    let mut pos = 0usize;
    while pos < data.len() {
        let mut best_len = 0usize;
        let mut best_dist = 0usize;
        if pos + MIN_MATCH <= data.len() {
            let h = hash(data, pos);
            let mut cand = head[h];
            let mut chain = 0;
            let limit = pos.saturating_sub(WINDOW);
            while cand >= 0 && chain < 128 {
                let c = cand as usize;
                if c < limit {
                    break;
                }
                let max = (data.len() - pos).min(MAX_MATCH);
                let mut l = 0usize;
                while l < max && data[c + l] == data[pos + l] {
                    l += 1;
                }
                if l > best_len {
                    best_len = l;
                    best_dist = pos - c;
                    if l == max {
                        break;
                    }
                }
                cand = prev[c];
                chain += 1;
            }
        }
        if best_len >= MIN_MATCH {
            let (sym, extra, n) = length_symbol(best_len);
            let (code, bits) = lit_code(sym);
            body.code(code, bits);
            body.bits(extra, n);
            let (dsym, dextra, dn) = distance_symbol(best_dist);
            body.code(dsym as u32, 5);
            body.bits(dextra, dn);
            for k in 0..best_len {
                let p = pos + k;
                if p + MIN_MATCH <= data.len() {
                    let h = hash(data, p);
                    prev[p] = head[h];
                    head[h] = p as i32;
                }
            }
            pos += best_len;
        } else {
            let (code, bits) = lit_code(data[pos] as u16);
            body.code(code, bits);
            if pos + MIN_MATCH <= data.len() {
                let h = hash(data, pos);
                prev[pos] = head[h];
                head[h] = pos as i32;
            }
            pos += 1;
        }
    }
    let (code, bits) = lit_code(256);
    body.code(code, bits);
    let body = body.finish();

    let mut out = Vec::with_capacity(body.len() + 6);
    out.push(0x78);
    out.push(0x01);
    out.extend_from_slice(&body);
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc32_known_vector() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn adler32_known_vector() {
        assert_eq!(adler32(b"Wikipedia"), 0x11e6_0398);
        assert_eq!(adler32(b""), 1);
    }

    #[test]
    fn round_trip_structured() {
        let mut data = Vec::new();
        for i in 0..5000 {
            data.push((i % 7) as u8);
        }
        let comp = deflate(&data);
        assert!(comp.len() < data.len());
        assert_eq!(inflate(&comp).unwrap(), data);
    }

    #[test]
    fn round_trip_random() {
        let mut data = Vec::new();
        let mut x = 0x1234_5678u32;
        for _ in 0..4096 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            data.push((x & 0xff) as u8);
        }
        assert_eq!(inflate(&deflate(&data)).unwrap(), data);
    }

    #[test]
    fn round_trip_empty_and_tiny() {
        assert_eq!(inflate(&deflate(b"")).unwrap(), b"");
        assert_eq!(inflate(&deflate(b"a")).unwrap(), b"a");
        assert_eq!(inflate(&deflate(b"ab")).unwrap(), b"ab");
    }

    #[test]
    fn inflate_stored_block() {
        // zlib header + stored block (BFINAL=1, BTYPE=00) + LEN/NLEN + data + adler.
        let payload = b"hello stored";
        let mut s = vec![0x78u8, 0x01, 0x01];
        s.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        s.extend_from_slice(&(!(payload.len() as u16)).to_le_bytes());
        s.extend_from_slice(payload);
        s.extend_from_slice(&adler32(payload).to_be_bytes());
        assert_eq!(inflate(&s).unwrap(), payload);
    }

    #[test]
    fn rejects_bad_header_and_truncation() {
        assert!(inflate(b"").is_err());
        assert!(inflate(&[0x78, 0x02, 0, 0, 0, 0]).is_err());
        let comp = deflate(b"some data to truncate");
        assert!(inflate(&comp[..comp.len() - 2]).is_err());
    }
}
