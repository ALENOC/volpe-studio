//! Reader for 7z archives compressed with LZMA, LZMA2, DEFLATE or stored.

use crate::{archive::{Entry, MAX_TOTAL}, lzma, zlib, IoError};

fn bad(text: &str) -> IoError {
    IoError::Format(format!("7z: {text}"))
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], IoError> {
        if n > self.0.len() {
            return Err(bad("the header is truncated"));
        }
        let (part, rest) = self.0.split_at(n);
        self.0 = rest;
        Ok(part)
    }

    fn byte(&mut self) -> Result<u8, IoError> {
        Ok(self.take(1)?[0])
    }

    /// Variable length number: the leading ones of the first byte count the extra bytes.
    fn number(&mut self) -> Result<usize, IoError> {
        let first = self.byte()?;
        let extra = first.leading_ones() as usize;
        let mut value = 0u64;
        for (i, byte) in self.take(extra)?.iter().enumerate() {
            value |= u64::from(*byte) << (8 * i);
        }
        if extra < 7 {
            value |= u64::from(first & (0x7f >> extra)) << (8 * extra);
        }
        usize::try_from(value).ok().filter(|v| *v <= MAX_TOTAL).ok_or_else(|| bad("a size is out of range"))
    }

    /// A count that must fit in the remaining header.
    fn count(&mut self) -> Result<usize, IoError> {
        let n = self.number()?;
        if n > self.0.len() * 8 + 8 { Err(bad("a count is out of range")) } else { Ok(n) }
    }

    fn bits(&mut self, n: usize) -> Result<Vec<bool>, IoError> {
        let bytes = self.take(n.div_ceil(8))?;
        Ok((0..n).map(|i| bytes[i / 8] & 0x80 >> (i % 8) != 0).collect())
    }

    /// Optional checksums for `n` items.
    fn digests(&mut self, n: usize) -> Result<Vec<Option<u32>>, IoError> {
        let known = if self.byte()? != 0 { vec![true; n] } else { self.bits(n)? };
        known.into_iter().map(|k| Ok(if k { Some(u32::from_le_bytes(self.take(4)?.try_into().unwrap())) } else { None })).collect()
    }
}

struct Folder {
    method: Vec<u8>,
    properties: Vec<u8>,
    size: usize,
    digest: Option<u32>,
}

#[derive(Default)]
struct Streams {
    start: usize,
    packed: Vec<usize>,
    folders: Vec<Folder>,
    /// Size and checksum of the files inside each folder.
    parts: Vec<Vec<(usize, Option<u32>)>>,
}

fn streams(r: &mut Reader<'_>) -> Result<Streams, IoError> {
    let mut out = Streams::default();
    loop {
        match r.byte()? {
            0 => break,
            6 => {
                out.start = r.number()?;
                let count = r.count()?;
                loop {
                    match r.byte()? {
                        0 => break,
                        9 => out.packed = (0..count).map(|_| r.number()).collect::<Result<_, _>>()?,
                        10 => drop(r.digests(count)?),
                        _ => return Err(bad("unknown pack information")),
                    }
                }
            }
            7 => folders(r, &mut out)?,
            8 => parts(r, &mut out)?,
            _ => return Err(bad("unknown stream information")),
        }
    }
    if out.parts.is_empty() {
        out.parts = out.folders.iter().map(|f| vec![(f.size, f.digest)]).collect();
    }
    Ok(out)
}

fn folders(r: &mut Reader<'_>, out: &mut Streams) -> Result<(), IoError> {
    if r.byte()? != 11 {
        return Err(bad("missing folders"));
    }
    let count = r.count()?;
    if r.byte()? != 0 {
        return Err(bad("external headers are not supported"));
    }
    for _ in 0..count {
        if r.number()? != 1 {
            return Err(bad("archives with filters or a password are not supported"));
        }
        let flags = r.byte()?;
        let method = r.take(usize::from(flags & 15))?.to_vec();
        if flags & 0x90 != 0 {
            return Err(bad("unsupported compression layout"));
        }
        let properties = if flags & 0x20 != 0 {
            let n = r.number()?;
            r.take(n)?.to_vec()
        } else {
            Vec::new()
        };
        out.folders.push(Folder { method, properties, size: 0, digest: None });
    }
    loop {
        match r.byte()? {
            0 => return Ok(()),
            12 => {
                for folder in &mut out.folders {
                    folder.size = r.number()?;
                }
            }
            10 => {
                for (folder, digest) in out.folders.iter_mut().zip(r.digests(count)?) {
                    folder.digest = digest;
                }
            }
            _ => return Err(bad("unknown folder information")),
        }
    }
}

fn parts(r: &mut Reader<'_>, out: &mut Streams) -> Result<(), IoError> {
    let mut counts = vec![1; out.folders.len()];
    let mut id = r.byte()?;
    if id == 13 {
        for n in &mut counts {
            *n = r.number()?;
        }
        id = r.byte()?;
    }
    let explicit: usize = counts.iter().map(|n| n.saturating_sub(1)).sum();
    if explicit > r.0.len() {
        return Err(bad("a count is out of range"));
    }
    let mut sizes: Vec<Vec<usize>> = counts.iter().map(|_| Vec::new()).collect();
    if explicit > 0 && id != 9 {
        return Err(bad("missing file sizes"));
    }
    for ((n, folder), sizes) in counts.iter().zip(&out.folders).zip(&mut sizes) {
        let mut left = folder.size;
        for _ in 1..*n {
            let size = r.number()?;
            left = left.checked_sub(size).ok_or_else(|| bad("invalid file sizes"))?;
            sizes.push(size);
        }
        if *n > 0 {
            sizes.push(left);
        }
    }
    if id == 9 {
        id = r.byte()?;
    }
    let single = |n: usize, f: &Folder| n == 1 && f.digest.is_some();
    let missing = counts.iter().zip(&out.folders).filter(|(n, f)| !single(**n, f)).map(|(n, _)| n).sum();
    let mut digests = Vec::new();
    while id != 0 {
        if id != 10 {
            return Err(bad("unknown file information"));
        }
        digests = r.digests(missing)?;
        id = r.byte()?;
    }
    let mut digests = digests.into_iter();
    out.parts = sizes.into_iter().zip(&out.folders).map(|(sizes, folder)| {
        if single(sizes.len(), folder) {
            return vec![(sizes[0], folder.digest)];
        }
        sizes.into_iter().map(|size| (size, digests.next().flatten())).collect()
    }).collect();
    Ok(())
}

fn unpack(data: &[u8], folder: &Folder) -> Result<Vec<u8>, IoError> {
    let out = match folder.method[..] {
        [0] => data.to_vec(),
        [0x21] => lzma::lzma2(data, folder.size)?,
        [3, 1, 1] => lzma::lzma(data, &folder.properties, folder.size)?,
        [4, 1, 8] => zlib::inflate_raw(data, folder.size)?,
        [6, 0xf1, ..] => return Err(bad("the archive is protected by a password")),
        _ => return Err(bad("unsupported compression method")),
    };
    if out.len() != folder.size {
        return Err(bad("a file is truncated"));
    }
    if folder.digest.is_some_and(|d| d != zlib::crc32(&out)) {
        return Err(bad("checksum mismatch"));
    }
    Ok(out)
}

/// Compressed bytes of every folder.
fn packed<'a>(data: &'a [u8], s: &Streams) -> Result<Vec<&'a [u8]>, IoError> {
    if s.packed.len() != s.folders.len() {
        return Err(bad("unsupported compression layout"));
    }
    let mut at = 32 + s.start;
    s.packed.iter().map(|size| {
        let part = data.get(at..at + size).ok_or_else(|| bad("the archive is truncated"))?;
        at += size;
        Ok(part)
    }).collect()
}

/// Extracts the files for which `want` returns true.
pub fn extract(data: &[u8], want: &dyn Fn(&str) -> bool) -> Result<Vec<Entry>, IoError> {
    let head = data.get(..32).ok_or_else(|| bad("the archive is truncated"))?;
    let number = |at: usize| u64::from_le_bytes(head[at..at + 8].try_into().unwrap());
    let start = usize::try_from(number(12)).ok().and_then(|v| v.checked_add(32)).ok_or_else(|| bad("invalid header"))?;
    let end = usize::try_from(number(20)).ok().and_then(|v| v.checked_add(start)).ok_or_else(|| bad("invalid header"))?;
    let mut header = data.get(start..end).ok_or_else(|| bad("the archive is truncated"))?.to_vec();
    if header.is_empty() {
        return Ok(Vec::new());
    }
    while header.first() == Some(&0x17) {
        let s = streams(&mut Reader(&header[1..]))?;
        let source = packed(data, &s)?;
        header = unpack(source.first().ok_or_else(|| bad("invalid header"))?, &s.folders[0])?;
    }
    let mut r = Reader(&header);
    if r.byte()? != 1 {
        return Err(bad("invalid header"));
    }
    let mut content = Streams::default();
    let mut files: Vec<(String, bool)> = Vec::new();
    loop {
        match r.byte()? {
            0 => break,
            4 => content = streams(&mut r)?,
            5 => files = names(&mut r)?,
            _ => return Err(bad("unknown header section")),
        }
    }
    let source = packed(data, &content)?;
    let mut files = files.into_iter();
    let mut out = Vec::new();
    let mut total = 0usize;
    for ((folder, parts), source) in content.folders.iter().zip(&content.parts).zip(source) {
        let mut wanted = Vec::new();
        let mut at = 0;
        for &(size, digest) in parts {
            let name = loop {
                match files.next() {
                    Some((_, true)) => {}
                    Some((name, false)) => break name,
                    None => return Err(bad("a file has no name")),
                }
            };
            if want(&name) {
                wanted.push((name, at..at + size, digest));
            }
            at += size;
        }
        if wanted.is_empty() {
            continue;
        }
        total = total.saturating_add(folder.size);
        if total > MAX_TOTAL {
            return Err(bad("the archive is too large"));
        }
        let block = unpack(source, folder)?;
        for (name, range, digest) in wanted {
            let part = block.get(range).ok_or_else(|| bad("a file is truncated"))?;
            if digest.is_some_and(|d| d != zlib::crc32(part)) {
                return Err(bad("checksum mismatch"));
            }
            out.push(Entry { name, data: part.to_vec() });
        }
    }
    Ok(out)
}

/// File names, each with a flag for entries without data.
fn names(r: &mut Reader<'_>) -> Result<Vec<(String, bool)>, IoError> {
    let count = r.count()?;
    let mut names = vec![String::new(); count];
    let mut empty = vec![false; count];
    loop {
        let id = r.byte()?;
        if id == 0 {
            break;
        }
        let size = r.number()?;
        let mut body = Reader(r.take(size)?);
        match id {
            14 => empty = body.bits(count)?,
            17 => {
                if body.byte()? != 0 {
                    return Err(bad("external headers are not supported"));
                }
                for name in &mut names {
                    let mut text = Vec::new();
                    loop {
                        let unit = u16::from_le_bytes(body.take(2)?.try_into().unwrap());
                        if unit == 0 {
                            break;
                        }
                        text.push(unit);
                    }
                    *name = String::from_utf16_lossy(&text);
                }
            }
            _ => {}
        }
    }
    Ok(names.into_iter().zip(empty).collect())
}
