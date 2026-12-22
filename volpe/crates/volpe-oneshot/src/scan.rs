//! Minimal text scanner with C `fscanf` / `fgets` / `atoi` semantics, enough for the device file.

/// Cursor over the bytes of a text file.
pub struct Scanner<'a> {
    s: &'a [u8],
    pos: usize,
}

fn is_space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c)
}

impl<'a> Scanner<'a> {
    /// New scanner at the start of `text`.
    pub fn new(text: &'a str) -> Self {
        Scanner { s: text.as_bytes(), pos: 0 }
    }

    /// Skips any whitespace, like a whitespace directive in a `scanf` format.
    pub fn skip_ws(&mut self) {
        while self.pos < self.s.len() && is_space(self.s[self.pos]) {
            self.pos += 1;
        }
    }

    /// `%d`: optional sign and decimal digits after leading whitespace.
    pub fn int(&mut self) -> Option<i32> {
        self.skip_ws();
        let start = self.pos;
        let mut p = self.pos;
        if p < self.s.len() && (self.s[p] == b'+' || self.s[p] == b'-') {
            p += 1;
        }
        let digits = p;
        while p < self.s.len() && self.s[p].is_ascii_digit() {
            p += 1;
        }
        if p == digits {
            return None;
        }
        let v: i64 = std::str::from_utf8(&self.s[start..p]).ok()?.parse().ok()?;
        self.pos = p;
        Some(v as i32)
    }

    /// `%f`: decimal floating point number (sign, digits, fraction, exponent, inf, nan).
    pub fn float(&mut self) -> Option<f32> {
        self.skip_ws();
        let rest = &self.s[self.pos..];
        let mut p = 0;
        if p < rest.len() && (rest[p] == b'+' || rest[p] == b'-') {
            p += 1;
        }
        let lower: Vec<u8> = rest[p..rest.len().min(p + 8)].iter().map(u8::to_ascii_lowercase).collect();
        for word in [&b"infinity"[..], b"inf", b"nan"] {
            if lower.starts_with(word) {
                let end = p + word.len();
                let t = std::str::from_utf8(&rest[..end]).ok()?.to_ascii_lowercase();
                self.pos += end;
                return t.replace("infinity", "inf").parse::<f32>().ok();
            }
        }
        let mut digits = 0;
        while p < rest.len() && rest[p].is_ascii_digit() {
            p += 1;
            digits += 1;
        }
        if p < rest.len() && rest[p] == b'.' {
            p += 1;
            while p < rest.len() && rest[p].is_ascii_digit() {
                p += 1;
                digits += 1;
            }
        }
        if digits == 0 {
            return None;
        }
        if p < rest.len() && (rest[p] == b'e' || rest[p] == b'E') {
            let mut q = p + 1;
            if q < rest.len() && (rest[q] == b'+' || rest[q] == b'-') {
                q += 1;
            }
            let e0 = q;
            while q < rest.len() && rest[q].is_ascii_digit() {
                q += 1;
            }
            if q > e0 {
                p = q;
            }
        }
        let v = std::str::from_utf8(&rest[..p]).ok()?.parse::<f32>().ok()?;
        self.pos += p;
        Some(v)
    }

    /// `fgets` with a buffer of `cap` bytes: up to and including the next newline, at most
    /// `cap - 1` bytes. `None` at end of input.
    pub fn line(&mut self, cap: usize) -> Option<&'a str> {
        if self.pos >= self.s.len() {
            return None;
        }
        let start = self.pos;
        let max_end = (start + cap.saturating_sub(1)).min(self.s.len());
        let mut p = start;
        while p < max_end {
            p += 1;
            if self.s[p - 1] == b'\n' {
                break;
            }
        }
        self.pos = p;
        std::str::from_utf8(&self.s[start..p]).ok()
    }
}

/// C `atoi`: leading whitespace, optional sign, digits; 0 when there is no number.
pub fn atoi(t: &str) -> i32 {
    let b = t.as_bytes();
    let mut p = 0;
    while p < b.len() && is_space(b[p]) {
        p += 1;
    }
    let neg = p < b.len() && b[p] == b'-';
    if p < b.len() && (b[p] == b'-' || b[p] == b'+') {
        p += 1;
    }
    let mut v: i64 = 0;
    while p < b.len() && b[p].is_ascii_digit() {
        v = (v * 10 + i64::from(b[p] - b'0')).min(i64::from(i32::MAX) + 1);
        p += 1;
    }
    let v = if neg { -v } else { v };
    v.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scanf_like() {
        let mut s = Scanner::new("  12 -3\n1.5e2 .5 x");
        assert_eq!(s.int(), Some(12));
        assert_eq!(s.int(), Some(-3));
        assert_eq!(s.float(), Some(150.0));
        assert_eq!(s.float(), Some(0.5));
        assert_eq!(s.float(), None);
        assert_eq!(s.int(), None);
    }

    #[test]
    fn fgets_and_atoi() {
        let mut s = Scanner::new("a b\r\nlast");
        assert_eq!(s.line(1024), Some("a b\r\n"));
        assert_eq!(s.line(1024), Some("last"));
        assert_eq!(s.line(1024), None);
        let mut s = Scanner::new("abcdef\n");
        assert_eq!(s.line(4), Some("abc"));
        assert_eq!(atoi(" 42x"), 42);
        assert_eq!(atoi("-7"), -7);
        assert_eq!(atoi("1,2,3"), 1);
        assert_eq!(atoi("x"), 0);
        assert_eq!(atoi("2\n"), 2);
    }
}
