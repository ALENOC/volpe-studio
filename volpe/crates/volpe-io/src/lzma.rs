//! LZMA and LZMA2 decompression for archive import.

use crate::IoError;

fn bad(text: &str) -> IoError {
    IoError::Format(format!("lzma: {text}"))
}

struct Range<'a> {
    data: &'a [u8],
    at: usize,
    range: u32,
    code: u32,
}

impl<'a> Range<'a> {
    fn new(data: &'a [u8]) -> Result<Self, IoError> {
        if data.len() < 5 || data[0] != 0 {
            return Err(bad("invalid stream start"));
        }
        Ok(Self { data, at: 5, range: u32::MAX, code: u32::from_be_bytes([data[1], data[2], data[3], data[4]]) })
    }

    fn fill(&mut self) -> Result<(), IoError> {
        if self.range < 1 << 24 {
            let byte = *self.data.get(self.at).ok_or_else(|| bad("unexpected end"))?;
            self.at += 1;
            self.range <<= 8;
            self.code = self.code << 8 | u32::from(byte);
        }
        Ok(())
    }

    fn bit(&mut self, chance: &mut u16) -> Result<usize, IoError> {
        self.fill()?;
        let bound = (self.range >> 11) * u32::from(*chance);
        if self.code < bound {
            self.range = bound;
            *chance += (2048 - *chance) >> 5;
            Ok(0)
        } else {
            self.range -= bound;
            self.code -= bound;
            *chance -= *chance >> 5;
            Ok(1)
        }
    }

    fn direct(&mut self, count: u32) -> Result<usize, IoError> {
        let mut out = 0;
        for _ in 0..count {
            self.fill()?;
            self.range >>= 1;
            let one = self.code >= self.range;
            if one {
                self.code -= self.range;
            }
            out = out << 1 | usize::from(one);
        }
        Ok(out)
    }

    /// Reads `bits` bits, most significant first, through a probability tree.
    fn tree(&mut self, chances: &mut [u16], bits: u32) -> Result<usize, IoError> {
        let mut node = 1;
        for _ in 0..bits {
            node = node << 1 | self.bit(&mut chances[node])?;
        }
        Ok(node - (1 << bits))
    }

    /// Like `tree`, least significant bit first.
    fn reverse_tree(&mut self, chances: &mut [u16], bits: u32) -> Result<usize, IoError> {
        let (mut node, mut out) = (1, 0);
        for i in 0..bits {
            let bit = self.bit(&mut chances[node])?;
            node = node << 1 | bit;
            out |= bit << i;
        }
        Ok(out)
    }
}

const HALF: u16 = 1024;

struct Lengths {
    choice: [u16; 2],
    low: [[u16; 8]; 16],
    mid: [[u16; 8]; 16],
    high: [u16; 256],
}

impl Lengths {
    fn new() -> Self {
        Self { choice: [HALF; 2], low: [[HALF; 8]; 16], mid: [[HALF; 8]; 16], high: [HALF; 256] }
    }

    fn read(&mut self, r: &mut Range<'_>, slot: usize) -> Result<usize, IoError> {
        if r.bit(&mut self.choice[0])? == 0 {
            Ok(r.tree(&mut self.low[slot], 3)?)
        } else if r.bit(&mut self.choice[1])? == 0 {
            Ok(8 + r.tree(&mut self.mid[slot], 3)?)
        } else {
            Ok(16 + r.tree(&mut self.high, 8)?)
        }
    }
}

/// Adaptive model carried across LZMA2 chunks.
struct Model {
    lc: u32,
    lp: u32,
    pb: u32,
    literal: Vec<u16>,
    matched: [[u16; 16]; 12],
    rep: [[u16; 12]; 3],
    rep0: [u16; 12],
    rep0_long: [[u16; 16]; 12],
    lengths: Lengths,
    rep_lengths: Lengths,
    slots: [[u16; 64]; 4],
    special: [u16; 128],
    align: [u16; 16],
    state: usize,
    last: [usize; 4],
}

impl Model {
    fn new(properties: u8) -> Result<Self, IoError> {
        let p = u32::from(properties);
        if p >= 225 {
            return Err(bad("invalid properties"));
        }
        let (lc, lp) = (p % 9, p / 9 % 5);
        Ok(Self {
            lc, lp, pb: p / 45,
            literal: vec![HALF; 0x300 << (lc + lp)],
            matched: [[HALF; 16]; 12], rep: [[HALF; 12]; 3], rep0: [HALF; 12], rep0_long: [[HALF; 16]; 12],
            lengths: Lengths::new(), rep_lengths: Lengths::new(),
            slots: [[HALF; 64]; 4], special: [HALF; 128], align: [HALF; 16],
            state: 0, last: [0; 4],
        })
    }

    /// Decodes until `out` holds `end` bytes. Matches may reach back to `start`.
    fn run(&mut self, r: &mut Range<'_>, out: &mut Vec<u8>, start: usize, end: usize) -> Result<(), IoError> {
        while out.len() < end {
            let at = out.len() - start;
            let slot = at & ((1 << self.pb) - 1);
            let state = self.state;
            if r.bit(&mut self.matched[state][slot])? == 0 {
                let previous = if at > 0 { usize::from(out[out.len() - 1]) } else { 0 };
                let context = (at & ((1 << self.lp) - 1)) << self.lc | previous >> (8 - self.lc);
                let chances = &mut self.literal[0x300 * context..][..0x300];
                let mut symbol = 1;
                if state >= 7 {
                    let back = self.last[0] + 1;
                    if back > at {
                        return Err(bad("invalid distance"));
                    }
                    let mut guide = usize::from(out[out.len() - back]);
                    while symbol < 0x100 {
                        let expected = guide >> 7 & 1;
                        guide <<= 1;
                        let bit = r.bit(&mut chances[(1 + expected) << 8 | symbol])?;
                        symbol = symbol << 1 | bit;
                        if bit != expected {
                            break;
                        }
                    }
                }
                while symbol < 0x100 {
                    symbol = symbol << 1 | r.bit(&mut chances[symbol])?;
                }
                out.push(symbol as u8);
                self.state = if state < 4 { 0 } else if state < 10 { state - 3 } else { state - 6 };
                continue;
            }
            let length;
            if r.bit(&mut self.rep[0][state])? == 0 {
                self.last.copy_within(0..3, 1);
                length = self.lengths.read(r, slot)?;
                self.state = if state < 7 { 7 } else { 10 };
                let high = r.tree(&mut self.slots[length.min(3)], 6)?;
                self.last[0] = if high < 4 {
                    high
                } else {
                    let bits = (high as u32 >> 1) - 1;
                    let base = (2 | high & 1) << bits;
                    if high < 14 {
                        base + r.reverse_tree(&mut self.special[base - high..], bits)?
                    } else {
                        base + (r.direct(bits - 4)? << 4) + r.reverse_tree(&mut self.align, 4)?
                    }
                };
                if self.last[0] == 0xffff_ffff {
                    return Err(bad("the stream ends early"));
                }
            } else {
                if r.bit(&mut self.rep[1][state])? == 0 {
                    if r.bit(&mut self.rep0_long[state][slot])? == 0 {
                        self.state = if state < 7 { 9 } else { 11 };
                        copy(out, start, self.last[0] + 1, 1)?;
                        continue;
                    }
                } else {
                    let pick = if r.bit(&mut self.rep[2][state])? == 0 { 1 } else { 2 + r.bit(&mut self.rep0[state])? };
                    let distance = self.last[pick];
                    self.last.copy_within(0..pick, 1);
                    self.last[0] = distance;
                }
                length = self.rep_lengths.read(r, slot)?;
                self.state = if state < 7 { 8 } else { 11 };
            }
            let length = length + 2;
            if length > end - out.len() {
                return Err(bad("more data than declared"));
            }
            copy(out, start, self.last[0] + 1, length)?;
        }
        Ok(())
    }
}

fn copy(out: &mut Vec<u8>, start: usize, distance: usize, length: usize) -> Result<(), IoError> {
    if distance > out.len() - start {
        return Err(bad("invalid distance"));
    }
    for _ in 0..length {
        out.push(out[out.len() - distance]);
    }
    Ok(())
}

/// Decodes a raw LZMA stream of known output size. `properties` are the
/// parameter byte and the dictionary size.
pub fn lzma(data: &[u8], properties: &[u8], size: usize) -> Result<Vec<u8>, IoError> {
    let mut model = Model::new(*properties.first().ok_or_else(|| bad("missing properties"))?)?;
    let mut out = Vec::new();
    model.run(&mut Range::new(data)?, &mut out, 0, size)?;
    Ok(out)
}

/// Decodes an LZMA2 stream of known output size.
pub fn lzma2(data: &[u8], size: usize) -> Result<Vec<u8>, IoError> {
    let mut out = Vec::new();
    let (mut at, mut start) = (0, 0);
    let mut model: Option<Model> = None;
    let mut properties = None;
    let take = |at: &mut usize, n: usize| -> Result<&[u8], IoError> {
        let part = data.get(*at..*at + n).ok_or_else(|| bad("unexpected end"))?;
        *at += n;
        Ok(part)
    };
    loop {
        let control = take(&mut at, 1)?[0];
        if control == 0 {
            break;
        }
        let head = take(&mut at, 2)?;
        let low = usize::from(head[0]) << 8 | usize::from(head[1]);
        if control < 0x80 {
            if control > 2 {
                return Err(bad("unknown chunk"));
            }
            if control == 1 {
                start = out.len();
            }
            let part = take(&mut at, low + 1)?;
            if part.len() > size - out.len() {
                return Err(bad("more data than declared"));
            }
            out.extend_from_slice(part);
            if let Some(m) = &mut model {
                m.state = 0;
            }
            continue;
        }
        let unpacked = (usize::from(control & 0x1f) << 16 | low) + 1;
        let head = take(&mut at, 2)?;
        let packed = (usize::from(head[0]) << 8 | usize::from(head[1])) + 1;
        let reset = control >> 5 & 3;
        if reset >= 2 {
            properties = Some(take(&mut at, 1)?[0]);
        }
        if reset == 3 {
            start = out.len();
        }
        if reset >= 1 {
            model = Some(Model::new(properties.ok_or_else(|| bad("missing properties"))?)?);
        }
        if unpacked > size - out.len() {
            return Err(bad("more data than declared"));
        }
        let end = out.len() + unpacked;
        let mut range = Range::new(take(&mut at, packed)?)?;
        model.as_mut().ok_or_else(|| bad("missing properties"))?.run(&mut range, &mut out, start, end)?;
    }
    if out.len() != size {
        return Err(bad("less data than declared"));
    }
    Ok(out)
}
