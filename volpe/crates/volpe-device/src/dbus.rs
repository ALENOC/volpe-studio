//! Minimal D-Bus client over the system bus socket: enough to call methods and
//! receive signals from the Bluetooth service, without external crates.

use std::{
    collections::VecDeque,
    io::{self, BufRead, BufReader, Read, Write},
    os::unix::net::UnixStream,
    time::{Duration, Instant},
};

/// Largest message accepted from the bus.
const MAX_MESSAGE: usize = 16 << 20;
const MAX_DEPTH: usize = 24;

/// A D-Bus value. Dictionaries are arrays of `Entry`.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Byte(u8),
    Bool(bool),
    I16(i16),
    U16(u16),
    I32(i32),
    U32(u32),
    I64(i64),
    U64(u64),
    F64(f64),
    Str(String),
    Path(String),
    Signature(String),
    /// Element signature and items.
    Array(String, Vec<Value>),
    Struct(Vec<Value>),
    Entry(Box<Value>, Box<Value>),
    Variant(Box<Value>),
}

impl Value {
    pub fn text(&self) -> Option<&str> {
        match self {
            Value::Str(s) | Value::Path(s) | Value::Signature(s) => Some(s),
            Value::Variant(v) => v.text(),
            _ => None,
        }
    }

    pub fn flag(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            Value::Variant(v) => v.flag(),
            _ => None,
        }
    }

    pub fn number(&self) -> Option<i64> {
        match self {
            Value::Byte(v) => Some(i64::from(*v)),
            Value::I16(v) => Some(i64::from(*v)),
            Value::U16(v) => Some(i64::from(*v)),
            Value::I32(v) => Some(i64::from(*v)),
            Value::U32(v) => Some(i64::from(*v)),
            Value::I64(v) => Some(*v),
            Value::Variant(v) => v.number(),
            _ => None,
        }
    }

    pub fn items(&self) -> &[Value] {
        match self {
            Value::Array(_, items) | Value::Struct(items) => items,
            Value::Variant(v) => v.items(),
            _ => &[],
        }
    }

    /// Value stored under a text key of a dictionary.
    pub fn get(&self, key: &str) -> Option<&Value> {
        self.items().iter().find_map(|item| match item {
            Value::Entry(k, v) if k.text() == Some(key) => Some(&**v),
            _ => None,
        })
    }

    pub fn bytes(&self) -> Option<Vec<u8>> {
        match self {
            Value::Array(sig, items) if sig == "y" => {
                Some(items.iter().filter_map(|v| if let Value::Byte(b) = v { Some(*b) } else { None }).collect())
            }
            Value::Variant(v) => v.bytes(),
            _ => None,
        }
    }

    fn signature(&self) -> String {
        match self {
            Value::Byte(_) => "y".into(),
            Value::Bool(_) => "b".into(),
            Value::I16(_) => "n".into(),
            Value::U16(_) => "q".into(),
            Value::I32(_) => "i".into(),
            Value::U32(_) => "u".into(),
            Value::I64(_) => "x".into(),
            Value::U64(_) => "t".into(),
            Value::F64(_) => "d".into(),
            Value::Str(_) => "s".into(),
            Value::Path(_) => "o".into(),
            Value::Signature(_) => "g".into(),
            Value::Array(sig, _) => format!("a{sig}"),
            Value::Struct(items) => format!("({})", items.iter().map(Value::signature).collect::<String>()),
            Value::Entry(k, v) => format!("{{{}{}}}", k.signature(), v.signature()),
            Value::Variant(_) => "v".into(),
        }
    }
}

/// `a{sv}` dictionary.
pub fn options(entries: &[(&str, Value)]) -> Value {
    Value::Array("{sv}".into(), entries.iter()
        .map(|(k, v)| Value::Entry(Box::new(Value::Str((*k).into())), Box::new(Value::Variant(Box::new(v.clone())))))
        .collect())
}

fn bad(text: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, text.into())
}

fn alignment(sig: u8) -> usize {
    match sig {
        b'n' | b'q' => 2,
        b'b' | b'i' | b'u' | b's' | b'o' | b'a' => 4,
        b'x' | b't' | b'd' | b'(' | b'{' => 8,
        _ => 1,
    }
}

fn pad(out: &mut Vec<u8>, to: usize) {
    while out.len() % to != 0 {
        out.push(0);
    }
}

fn encode(out: &mut Vec<u8>, value: &Value) {
    pad(out, alignment(value.signature().as_bytes()[0]));
    let text = |out: &mut Vec<u8>, s: &str| {
        out.extend((s.len() as u32).to_le_bytes());
        out.extend(s.as_bytes());
        out.push(0);
    };
    match value {
        Value::Byte(v) => out.push(*v),
        Value::Bool(v) => out.extend(u32::from(*v).to_le_bytes()),
        Value::I16(v) => out.extend(v.to_le_bytes()),
        Value::U16(v) => out.extend(v.to_le_bytes()),
        Value::I32(v) => out.extend(v.to_le_bytes()),
        Value::U32(v) => out.extend(v.to_le_bytes()),
        Value::I64(v) => out.extend(v.to_le_bytes()),
        Value::U64(v) => out.extend(v.to_le_bytes()),
        Value::F64(v) => out.extend(v.to_le_bytes()),
        Value::Str(s) | Value::Path(s) => text(out, s),
        Value::Signature(s) => {
            out.push(s.len() as u8);
            out.extend(s.as_bytes());
            out.push(0);
        }
        Value::Array(sig, items) => {
            let at = out.len();
            out.extend([0; 4]);
            pad(out, alignment(sig.as_bytes()[0]));
            let start = out.len();
            for item in items {
                encode(out, item);
            }
            let size = ((out.len() - start) as u32).to_le_bytes();
            out[at..at + 4].copy_from_slice(&size);
        }
        Value::Struct(items) => items.iter().for_each(|item| encode(out, item)),
        Value::Entry(k, v) => {
            encode(out, k);
            encode(out, v);
        }
        Value::Variant(v) => {
            encode(out, &Value::Signature(v.signature()));
            encode(out, v);
        }
    }
}

/// Length of the first complete type in a signature.
fn first_type(sig: &[u8]) -> io::Result<usize> {
    match sig.first() {
        Some(b'a') => Ok(1 + first_type(&sig[1..])?),
        Some(open @ (b'(' | b'{')) => {
            let close = if *open == b'(' { b')' } else { b'}' };
            let mut at = 1;
            while sig.get(at).ok_or_else(|| bad("open signature"))? != &close {
                at += first_type(&sig[at..])?;
            }
            Ok(at + 1)
        }
        Some(_) => Ok(1),
        None => Err(bad("empty signature")),
    }
}

struct Reader<'a> {
    data: &'a [u8],
    at: usize,
    depth: usize,
}

impl Reader<'_> {
    fn take(&mut self, n: usize) -> io::Result<&[u8]> {
        let end = self.at.checked_add(n).filter(|&e| e <= self.data.len()).ok_or_else(|| bad("message too short"))?;
        let part = &self.data[self.at..end];
        self.at = end;
        Ok(part)
    }

    fn array<const N: usize>(&mut self) -> io::Result<[u8; N]> {
        self.at = self.at.next_multiple_of(N);
        Ok(self.take(N)?.try_into().unwrap())
    }

    fn u32(&mut self) -> io::Result<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    fn text(&mut self, len: usize) -> io::Result<String> {
        let s = String::from_utf8_lossy(self.take(len)?).into_owned();
        self.take(1)?;
        Ok(s)
    }

    fn value(&mut self, sig: &[u8]) -> io::Result<Value> {
        if self.depth >= MAX_DEPTH {
            return Err(bad("message nested too deeply"));
        }
        self.depth += 1;
        let value = match sig.first().ok_or_else(|| bad("empty signature"))? {
            b'y' => Value::Byte(self.take(1)?[0]),
            b'b' => Value::Bool(self.u32()? != 0),
            b'n' => Value::I16(i16::from_le_bytes(self.array()?)),
            b'q' => Value::U16(u16::from_le_bytes(self.array()?)),
            b'i' => Value::I32(i32::from_le_bytes(self.array()?)),
            b'u' | b'h' => Value::U32(self.u32()?),
            b'x' => Value::I64(i64::from_le_bytes(self.array()?)),
            b't' => Value::U64(u64::from_le_bytes(self.array()?)),
            b'd' => Value::F64(f64::from_le_bytes(self.array()?)),
            kind @ (b's' | b'o') => {
                let len = self.u32()? as usize;
                let text = self.text(len)?;
                if *kind == b's' { Value::Str(text) } else { Value::Path(text) }
            }
            b'g' => {
                let len = self.take(1)?[0] as usize;
                Value::Signature(self.text(len)?)
            }
            b'v' => {
                let len = self.take(1)?[0] as usize;
                let inner = self.text(len)?;
                Value::Variant(Box::new(self.value(inner.as_bytes())?))
            }
            b'a' => {
                let item = &sig[1..first_type(sig)?];
                let len = self.u32()? as usize;
                self.at = self.at.next_multiple_of(alignment(item[0]));
                let end = self.at.checked_add(len).filter(|&e| e <= self.data.len()).ok_or_else(|| bad("array too long"))?;
                let mut items = Vec::new();
                while self.at < end {
                    items.push(self.value(item)?);
                }
                Value::Array(String::from_utf8_lossy(item).into_owned(), items)
            }
            b'(' | b'{' => {
                self.at = self.at.next_multiple_of(8);
                let mut rest = &sig[1..first_type(sig)? - 1];
                let mut items = Vec::new();
                while !rest.is_empty() {
                    let len = first_type(rest)?;
                    items.push(self.value(&rest[..len])?);
                    rest = &rest[len..];
                }
                if sig[0] == b'(' {
                    Value::Struct(items)
                } else {
                    let [k, v] = <[Value; 2]>::try_from(items).map_err(|_| bad("dictionary entry without two parts"))?;
                    Value::Entry(Box::new(k), Box::new(v))
                }
            }
            other => return Err(bad(format!("unknown type {}", *other as char))),
        };
        self.depth -= 1;
        Ok(value)
    }
}

/// A received message.
#[derive(Debug, Clone)]
pub struct Message {
    kind: u8,
    reply_to: Option<u32>,
    pub path: Option<String>,
    pub member: Option<String>,
    error: Option<String>,
    pub body: Vec<Value>,
}

const CALL: u8 = 1;
const REPLY: u8 = 2;
const ERROR: u8 = 3;
const SIGNAL: u8 = 4;

fn parse(data: &[u8]) -> io::Result<Message> {
    let mut r = Reader { data, at: 12, depth: 0 };
    let fields = r.value(b"a(yv)")?;
    r.at = r.at.next_multiple_of(8);
    let mut m = Message { kind: data[1], reply_to: None, path: None, member: None, error: None, body: Vec::new() };
    let mut signature = String::new();
    for field in fields.items() {
        let [Value::Byte(code), value] = field.items() else { continue };
        let text = || value.text().map(str::to_owned);
        match code {
            1 => m.path = text(),
            3 => m.member = text(),
            4 => m.error = text(),
            5 => m.reply_to = value.number().map(|n| n as u32),
            8 => signature = text().unwrap_or_default(),
            _ => {}
        }
    }
    let mut body = Reader { data: &data[r.at.min(data.len())..], at: 0, depth: 0 };
    let mut rest = signature.as_bytes();
    while !rest.is_empty() {
        let len = first_type(rest)?;
        m.body.push(body.value(&rest[..len])?);
        rest = &rest[len..];
    }
    Ok(m)
}

fn build_call(serial: u32, destination: &str, path: &str, interface: &str, member: &str, args: &[Value]) -> Vec<u8> {
    let mut body = Vec::new();
    args.iter().for_each(|arg| encode(&mut body, arg));
    let field = |code: u8, value: Value| Value::Struct(vec![Value::Byte(code), Value::Variant(Box::new(value))]);
    let mut fields = vec![
        field(1, Value::Path(path.into())), field(2, Value::Str(interface.into())),
        field(3, Value::Str(member.into())), field(6, Value::Str(destination.into())),
    ];
    if !args.is_empty() {
        fields.push(field(8, Value::Signature(args.iter().map(Value::signature).collect())));
    }
    let mut out = vec![b'l', CALL, 0, 1];
    out.extend((body.len() as u32).to_le_bytes());
    out.extend(serial.to_le_bytes());
    encode(&mut out, &Value::Array("(yv)".into(), fields));
    pad(&mut out, 8);
    out.extend(body);
    out
}

/// Connection to the system bus.
pub struct Bus {
    stream: UnixStream,
    buffer: Vec<u8>,
    serial: u32,
    signals: VecDeque<Message>,
}

impl Bus {
    pub fn system() -> io::Result<Self> {
        let mut stream = UnixStream::connect("/run/dbus/system_bus_socket")
            .or_else(|_| UnixStream::connect("/var/run/dbus/system_bus_socket"))?;
        stream.set_read_timeout(Some(Duration::from_secs(5)))?;
        // SAFETY: `getuid` has no preconditions.
        let uid = unsafe { libc::getuid() }.to_string();
        let hex: String = uid.bytes().map(|b| format!("{b:02x}")).collect();
        stream.write_all(format!("\0AUTH EXTERNAL {hex}\r\n").as_bytes())?;
        let mut line = String::new();
        BufReader::with_capacity(1, stream.try_clone()?).read_line(&mut line)?;
        if !line.starts_with("OK") {
            return Err(io::Error::new(io::ErrorKind::PermissionDenied, "the system bus refused the connection"));
        }
        stream.write_all(b"BEGIN\r\n")?;
        let mut bus = Self { stream, buffer: Vec::new(), serial: 0, signals: VecDeque::new() };
        bus.call("org.freedesktop.DBus", "/org/freedesktop/DBus", "org.freedesktop.DBus", "Hello", &[], Duration::from_secs(5))?;
        Ok(bus)
    }

    /// Reads one message, or `None` when nothing arrives before `deadline`.
    fn receive(&mut self, deadline: Instant) -> io::Result<Option<Message>> {
        loop {
            if self.buffer.len() >= 16 {
                if self.buffer[0] != b'l' {
                    return Err(bad("unsupported byte order"));
                }
                let word = |at: usize| u32::from_le_bytes(self.buffer[at..at + 4].try_into().unwrap()) as usize;
                let total = (16 + word(12)).next_multiple_of(8) + word(4);
                if total > MAX_MESSAGE {
                    return Err(bad("message too large"));
                }
                if self.buffer.len() >= total {
                    let message = parse(&self.buffer[..total]);
                    self.buffer.drain(..total);
                    return message.map(Some);
                }
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(None);
            }
            self.stream.set_read_timeout(Some(left))?;
            let mut chunk = [0u8; 8192];
            match self.stream.read(&mut chunk) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "the system bus closed the connection")),
                Ok(n) => self.buffer.extend_from_slice(&chunk[..n]),
                Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => return Ok(None),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
    }

    /// Calls a method and returns the reply arguments.
    pub fn call(&mut self, destination: &str, path: &str, interface: &str, member: &str, args: &[Value], timeout: Duration) -> io::Result<Vec<Value>> {
        self.serial += 1;
        let serial = self.serial;
        self.stream.write_all(&build_call(serial, destination, path, interface, member, args))?;
        let deadline = Instant::now() + timeout;
        while let Some(message) = self.receive(deadline)? {
            match message.kind {
                REPLY if message.reply_to == Some(serial) => return Ok(message.body),
                ERROR if message.reply_to == Some(serial) => {
                    let name = message.error.unwrap_or_default();
                    let text = message.body.first().and_then(Value::text).unwrap_or(&name).to_owned();
                    return Err(io::Error::other(text));
                }
                SIGNAL => self.keep(message),
                _ => {}
            }
        }
        Err(io::Error::new(io::ErrorKind::TimedOut, format!("{member}: no answer")))
    }

    fn keep(&mut self, message: Message) {
        if self.signals.len() >= 512 {
            self.signals.pop_front();
        }
        self.signals.push_back(message);
    }

    /// Asks the bus to deliver the signals matching `rule`.
    pub fn watch(&mut self, rule: &str) -> io::Result<()> {
        let args = [Value::Str(rule.into())];
        self.call("org.freedesktop.DBus", "/org/freedesktop/DBus", "org.freedesktop.DBus", "AddMatch", &args, Duration::from_secs(5)).map(drop)
    }

    /// Next signal, waiting up to `timeout`.
    pub fn signal(&mut self, timeout: Duration) -> io::Result<Option<Message>> {
        if let Some(message) = self.signals.pop_front() {
            return Ok(Some(message));
        }
        let deadline = Instant::now() + timeout;
        while let Some(message) = self.receive(deadline)? {
            if message.kind == SIGNAL {
                return Ok(Some(message));
            }
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calls_survive_encoding() {
        let args = [
            Value::Array("y".into(), b"X+400".iter().map(|&b| Value::Byte(b)).collect()),
            options(&[("type", Value::Str("command".into())), ("offset", Value::U16(3))]),
            Value::Bool(true),
        ];
        let data = build_call(7, "org.bluez", "/a/b", "org.bluez.Test", "WriteValue", &args);
        let back = parse(&data).unwrap();
        assert_eq!((back.path.as_deref(), back.member.as_deref()), (Some("/a/b"), Some("WriteValue")));
        assert_eq!(back.body, args);
        assert_eq!(back.body[0].bytes().unwrap(), b"X+400");
        assert_eq!(back.body[1].get("offset").and_then(Value::number), Some(3));
    }

    #[test]
    fn damaged_messages_are_errors() {
        let data = build_call(1, "a.b", "/", "a.b", "C", &[Value::Str("hello".into())]);
        for cut in 16..data.len() {
            assert!(parse(&data[..cut]).is_err() || cut >= data.len() - 1, "cut at {cut}");
        }
        assert!(first_type(b"a{s").is_err());
        assert!(Reader { data: &[0; 64], at: 0, depth: 0 }.value(b"z").is_err());
    }
}
