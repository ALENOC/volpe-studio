//! In-memory reading of zip and 7z archives. Nothing is written to disk, so
//! names inside an archive can never reach other files.

use crate::{sevenzip, zlib, IoError};

/// Largest amount of data taken from one archive.
pub(crate) const MAX_TOTAL: usize = 8 << 30;

/// One file of an archive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// Path inside the archive, with `/` separators.
    pub name: String,
    pub data: Vec<u8>,
}

/// Whether the data starts like a supported archive.
pub fn is_archive(data: &[u8]) -> bool {
    data.starts_with(b"PK\x03\x04") || data.starts_with(b"7z\xbc\xaf\x27\x1c")
}

/// Extracts the files whose name satisfies `want`.
pub fn extract(data: &[u8], want: impl Fn(&str) -> bool) -> Result<Vec<Entry>, IoError> {
    let want = |name: &str| want(&name.replace('\\', "/"));
    let mut entries = if data.starts_with(b"7z") { sevenzip::extract(data, &want)? } else { unzip(data, &want)? };
    for entry in &mut entries {
        entry.name = entry.name.replace('\\', "/");
    }
    Ok(entries)
}

fn bad(text: &str) -> IoError {
    IoError::Format(format!("zip: {text}"))
}

fn number(data: &[u8], at: usize, size: usize) -> Result<u64, IoError> {
    let bytes = at.checked_add(size).and_then(|end| data.get(at..end)).ok_or_else(|| bad("the archive is truncated"))?;
    Ok(bytes.iter().rev().fold(0, |value, byte| value << 8 | u64::from(*byte)))
}

fn unzip(data: &[u8], want: &dyn Fn(&str) -> bool) -> Result<Vec<Entry>, IoError> {
    // The directory record sits at the end, before a comment of up to 64 KiB.
    let end = data.windows(4).rev().take(66_000).position(|w| w == b"PK\x05\x06")
        .map(|back| data.len() - 4 - back).ok_or_else(|| bad("not a complete archive"))?;
    let mut count = number(data, end + 10, 2)?;
    let mut at = number(data, end + 16, 4)?;
    if (count == 0xffff || at == 0xffff_ffff) && end >= 20 && data[end - 20..].starts_with(b"PK\x06\x07") {
        let record = usize::try_from(number(data, end - 12, 8)?).map_err(|_| bad("invalid directory"))?;
        count = number(data, record.saturating_add(32), 8)?;
        at = number(data, record.saturating_add(48), 8)?;
    }
    let mut at = usize::try_from(at).map_err(|_| bad("invalid directory"))?;
    let mut out = Vec::new();
    let mut total = 0;
    for _ in 0..count {
        if number(data, at, 4)? != 0x0201_4b50 {
            return Err(bad("invalid directory"));
        }
        let field = |offset, size| number(data, at + offset, size);
        let (flags, method, crc) = (field(8, 2)?, field(10, 2)?, field(16, 4)?);
        let mut sizes = [field(24, 4)?, field(20, 4)?, field(42, 4)?];
        let (name_len, extra_len, comment_len) = (field(28, 2)? as usize, field(30, 2)? as usize, field(32, 2)? as usize);
        let name = data.get(at + 46..at + 46 + name_len).ok_or_else(|| bad("the archive is truncated"))?;
        let name = String::from_utf8_lossy(name).into_owned();
        // Sizes that do not fit 32 bits are listed in an extra field, in this order.
        let (mut extra, extra_end) = (at + 46 + name_len, at + 46 + name_len + extra_len);
        while extra + 4 <= extra_end {
            let (id, len) = (number(data, extra, 2)?, number(data, extra + 2, 2)? as usize);
            if id == 1 {
                let mut value = extra + 4;
                for size in sizes.iter_mut().filter(|s| **s == 0xffff_ffff) {
                    *size = number(data, value, 8)?;
                    value += 8;
                }
            }
            extra += 4 + len;
        }
        at = extra_end + comment_len;
        if name.ends_with('/') || !want(&name) {
            continue;
        }
        if flags & 1 != 0 {
            return Err(bad("the archive is protected by a password"));
        }
        let [size, packed, local] = sizes.map(|v| usize::try_from(v).unwrap_or(usize::MAX));
        total = size.saturating_add(total);
        if total > MAX_TOTAL {
            return Err(bad("the archive is too large"));
        }
        if number(data, local, 4)? != 0x0403_4b50 {
            return Err(bad("invalid file header"));
        }
        let start = local + 30 + number(data, local + 26, 2)? as usize + number(data, local + 28, 2)? as usize;
        let source = start.checked_add(packed).and_then(|end| data.get(start..end)).ok_or_else(|| bad("the archive is truncated"))?;
        let content = match method {
            0 => source.to_vec(),
            8 => zlib::inflate_raw(source, size)?,
            _ => return Err(bad("unsupported compression method")),
        };
        if content.len() != size || u64::from(zlib::crc32(&content)) != crc {
            return Err(bad("checksum mismatch"));
        }
        out.push(Entry { name, data: content });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::Command;

    fn noise(len: usize) -> Vec<u8> {
        let mut x = 7u32;
        (0..len).map(|i| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            if i % 5 < 3 { (i / 97) as u8 } else { (x >> 27) as u8 }
        }).collect()
    }

    /// Compares with archives written by the `7z` tool, when it is installed.
    #[test]
    fn reads_archives_of_an_independent_writer() {
        let dir = std::env::temp_dir().join(format!("volpe-archive-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("in/sub")).unwrap();
        let files = [("a.txt", b"hello".repeat(40)), ("empty", Vec::new()), ("sub/big.bin", noise(3_000_000)), ("sub/b.txt", noise(100))];
        for (name, data) in &files {
            std::fs::write(dir.join("in").join(name), data).unwrap();
        }
        for (i, options) in [&["-tzip"][..], &["-tzip", "-mx=0"], &["-t7z"], &["-t7z", "-m0=lzma", "-mhc=off"], &["-t7z", "-m0=lzma:lc=1:lp=2:pb=0"], &["-t7z", "-m0=deflate", "-ms=off"], &["-t7z", "-mx=0"]].iter().enumerate() {
            let path = dir.join(format!("{i}.arc"));
            match Command::new("7z").arg("a").args(*options).arg(&path).arg("./").current_dir(dir.join("in")).output() {
                Ok(run) => assert!(run.status.success(), "{options:?}"),
                Err(_) => return,
            }
            let data = std::fs::read(&path).unwrap();
            assert!(is_archive(&data));
            let found = extract(&data, |name| !name.ends_with("b.txt")).unwrap_or_else(|e| panic!("{options:?}: {e}"));
            for (name, content) in files.iter().filter(|f| !f.0.ends_with("b.txt") && !f.1.is_empty()) {
                assert!(found.iter().any(|e| e.name == *name && e.data == *content), "{options:?} {name}");
            }
            assert!(!found.iter().any(|e| e.name.ends_with("b.txt")));
            for cut in [data.len() / 2, data.len() - 3, 40] {
                let _ = extract(&data[..cut], |_| true);
            }
            let mut broken = data.clone();
            for at in (0..broken.len()).step_by(broken.len() / 8 + 1) {
                broken[at] ^= 0x55;
                let _ = extract(&broken, |_| true);
                broken[at] ^= 0x55;
            }
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn refuses_password_archives() {
        let dir = std::env::temp_dir().join(format!("volpe-archive-pw-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("a.txt"), b"secret").unwrap();
        for (kind, name) in [("-tzip", "p.zip"), ("-t7z", "p.7z")] {
            if Command::new("7z").args(["a", kind, "-pabc", name, "a.txt"]).current_dir(&dir).output().is_err() {
                return;
            }
            let error = extract(&std::fs::read(dir.join(name)).unwrap(), |_| true).unwrap_err();
            assert!(error.to_string().contains("password"), "{error}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
