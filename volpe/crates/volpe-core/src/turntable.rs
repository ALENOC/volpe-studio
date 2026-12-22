//! Motorized turntable control over a byte transport (USB-serial or BLE).
//!
//! The platform is driven by short framed commands: set speed, set step angle,
//! start/stop rotation and toggle the ring light, plus a status query. This
//! module owns the command framing and the controller state machine; the actual
//! port is abstracted behind [`Transport`] so the protocol can be exercised
//! without hardware. Binding a real serial port or BLE characteristic to
//! [`Transport`] is the hardware-gated step and stays pending.
//!
//! Frame layout:
//! `[0xA5, 0x5A, cmd, len, payload[len], xor]` where `xor` is the exclusive-or of
//! `cmd`, `len` and every payload byte. Replies use the same layout.

use std::sync::{atomic::{AtomicBool, Ordering}, Arc};

/// First synchronization byte of a frame.
pub const SYNC0: u8 = 0xA5;
/// Second synchronization byte of a frame.
pub const SYNC1: u8 = 0x5A;

/// Command: set rotation speed (one payload byte).
pub const CMD_SET_SPEED: u8 = 0x01;
/// Command: set step angle in hundredths of a degree (two little-endian bytes).
pub const CMD_SET_STEP: u8 = 0x02;
/// Command: start continuous rotation (no payload).
pub const CMD_START: u8 = 0x03;
/// Command: stop rotation (no payload).
pub const CMD_STOP: u8 = 0x04;
/// Command: toggle the ring light (one payload byte, 0 or 1).
pub const CMD_RING_LIGHT: u8 = 0x05;
/// Command: query controller status (no payload).
pub const CMD_QUERY: u8 = 0x06;
/// Reply command carrying the status payload.
pub const CMD_STATUS: u8 = 0x86;

/// Nordic UART Service UUID for wireless turntable control.
pub const NUS_SERVICE_UUID: &str = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
/// Nordic UART Service RX characteristic UUID (write commands).
pub const NUS_RX_CHAR_UUID: &str = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
/// Nordic UART Service TX characteristic UUID (notifications / replies).
pub const NUS_TX_CHAR_UUID: &str = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";
/// Standard BLE advertising device-name prefix for turntables.
pub const BLE_NAME_PREFIX: &str = "MTT2-";

/// Largest payload accepted in a frame.
pub const MAX_PAYLOAD: usize = 16;

/// Error of the turntable controller.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TurntableError {
    /// The transport failed.
    Io(String),
    /// A frame was malformed or its checksum did not match.
    Frame(String),
    /// A command was issued before the controller reported connected.
    NotConnected,
}

impl std::fmt::Display for TurntableError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            TurntableError::Io(m) => write!(f, "transport error: {m}"),
            TurntableError::Frame(m) => write!(f, "frame error: {m}"),
            TurntableError::NotConnected => write!(f, "turntable not connected"),
        }
    }
}

impl std::error::Error for TurntableError {}

/// A bidirectional byte channel to the turntable board.
pub trait Transport {
    /// Sends every byte of `data`.
    fn write_all(&mut self, data: &[u8]) -> Result<(), TurntableError>;
    /// Reads up to `buf.len()` bytes, returning how many were read.
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TurntableError>;
}

impl<T: Transport + ?Sized> Transport for Box<T> {
    fn write_all(&mut self, data: &[u8]) -> Result<(), TurntableError> {
        (**self).write_all(data)
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TurntableError> {
        (**self).read(buf)
    }
}

/// Exclusive-or checksum of `cmd`, `len` and the payload.
fn checksum(cmd: u8, payload: &[u8]) -> u8 {
    let mut x = cmd ^ payload.len() as u8;
    for &b in payload {
        x ^= b;
    }
    x
}

/// Builds a framed command from a command byte and its payload.
///
/// Panics when the payload exceeds [`MAX_PAYLOAD`].
pub fn encode_command(cmd: u8, payload: &[u8]) -> Vec<u8> {
    assert!(payload.len() <= MAX_PAYLOAD, "payload too large");
    let mut out = Vec::with_capacity(5 + payload.len());
    out.push(SYNC0);
    out.push(SYNC1);
    out.push(cmd);
    out.push(payload.len() as u8);
    out.extend_from_slice(payload);
    out.push(checksum(cmd, payload));
    out
}

/// Parses one frame from the front of `buf`, returning `(cmd, payload)` and the
/// number of bytes consumed. Errors on a bad sync, a truncated frame or a
/// checksum mismatch.
pub fn parse_frame(buf: &[u8]) -> Result<(u8, Vec<u8>, usize), TurntableError> {
    if buf.len() < 5 {
        return Err(TurntableError::Frame("short frame".into()));
    }
    if buf[0] != SYNC0 || buf[1] != SYNC1 {
        return Err(TurntableError::Frame("bad sync".into()));
    }
    let cmd = buf[2];
    let len = buf[3] as usize;
    if len > MAX_PAYLOAD {
        return Err(TurntableError::Frame("payload too large".into()));
    }
    let total = 4 + len + 1;
    if buf.len() < total {
        return Err(TurntableError::Frame("truncated frame".into()));
    }
    let payload = &buf[4..4 + len];
    if checksum(cmd, payload) != buf[4 + len] {
        return Err(TurntableError::Frame("checksum mismatch".into()));
    }
    Ok((cmd, payload.to_vec(), total))
}

/// Decoded status payload of a [`CMD_STATUS`] reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Whether the board reports a link.
    pub connected: bool,
    /// Whether rotation is running.
    pub running: bool,
    /// Whether the ring light is on.
    pub ring_light: bool,
    /// Current speed setting.
    pub speed: u8,
    /// Current step angle in hundredths of a degree.
    pub step: u16,
}

impl Status {
    /// Parses the six-byte status payload.
    pub fn from_payload(p: &[u8]) -> Result<Status, TurntableError> {
        if p.len() < 6 {
            return Err(TurntableError::Frame("short status payload".into()));
        }
        Ok(Status {
            connected: p[0] != 0,
            running: p[1] != 0,
            ring_light: p[2] != 0,
            speed: p[3],
            step: u16::from_le_bytes([p[4], p[5]]),
        })
    }

    /// Encodes the six-byte status payload.
    pub fn to_payload(self) -> [u8; 6] {
        let step = self.step.to_le_bytes();
        [
            u8::from(self.connected),
            u8::from(self.running),
            u8::from(self.ring_light),
            self.speed,
            step[0],
            step[1],
        ]
    }
}

/// A turntable controller bound to a transport. Tracks the last commanded state
/// and refreshes it from status replies.
pub struct Controller<T: Transport> {
    transport: T,
    connected: bool,
    running: bool,
    ring_light: bool,
    speed: u8,
    step: u16,
}

impl<T: Transport> Controller<T> {
    /// Wraps `transport` in a disconnected controller.
    pub fn new(transport: T) -> Self {
        Controller { transport, connected: false, running: false, ring_light: false, speed: 0, step: 0 }
    }

    /// Whether the board last reported a link.
    pub fn is_connected(&self) -> bool {
        self.connected
    }

    /// Whether rotation is running.
    pub fn is_running(&self) -> bool {
        self.running
    }

    /// Whether the ring light is on.
    pub fn ring_light(&self) -> bool {
        self.ring_light
    }

    /// Last commanded speed.
    pub fn speed(&self) -> u8 {
        self.speed
    }

    /// Last commanded step angle in hundredths of a degree.
    pub fn step(&self) -> u16 {
        self.step
    }

    /// Borrows the underlying transport.
    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn send(&mut self, cmd: u8, payload: &[u8]) -> Result<(), TurntableError> {
        let frame = encode_command(cmd, payload);
        self.transport.write_all(&frame)
    }

    /// Queries the board and applies the returned status. Accumulates partial reads
    /// until a complete frame arrives.
    pub fn poll_status(&mut self) -> Result<Status, TurntableError> {
        self.send(CMD_QUERY, &[])?;
        let mut buf = Vec::with_capacity(64);
        let mut tmp = [0u8; 64];
        for _ in 0..8 {
            let n = self.transport.read(&mut tmp)?;
            if n == 0 {
                break;
            }
            buf.extend_from_slice(&tmp[..n]);
            match parse_frame(&buf) {
                Ok((cmd, payload, _)) => {
                    if cmd != CMD_STATUS {
                        return Err(TurntableError::Frame("unexpected reply command".into()));
                    }
                    let s = Status::from_payload(&payload)?;
                    self.connected = s.connected;
                    self.running = s.running;
                    self.ring_light = s.ring_light;
                    self.speed = s.speed;
                    self.step = s.step;
                    return Ok(s);
                }
                Err(TurntableError::Frame(m)) if m == "short frame" || m == "truncated frame" => continue,
                Err(e) => return Err(e),
            }
        }
        Err(TurntableError::Frame("incomplete status reply".into()))
    }

    fn require_connected(&self) -> Result<(), TurntableError> {
        if self.connected {
            Ok(())
        } else {
            Err(TurntableError::NotConnected)
        }
    }

    /// Sets the rotation speed.
    pub fn set_speed(&mut self, speed: u8) -> Result<(), TurntableError> {
        self.require_connected()?;
        self.send(CMD_SET_SPEED, &[speed])?;
        self.speed = speed;
        Ok(())
    }

    /// Sets the step angle in hundredths of a degree.
    pub fn set_step(&mut self, step: u16) -> Result<(), TurntableError> {
        self.require_connected()?;
        self.send(CMD_SET_STEP, &step.to_le_bytes())?;
        self.step = step;
        Ok(())
    }

    /// Starts continuous rotation.
    pub fn start(&mut self) -> Result<(), TurntableError> {
        self.require_connected()?;
        self.send(CMD_START, &[])?;
        self.running = true;
        Ok(())
    }

    /// Stops rotation.
    pub fn stop(&mut self) -> Result<(), TurntableError> {
        self.require_connected()?;
        self.send(CMD_STOP, &[])?;
        self.running = false;
        Ok(())
    }

    /// Toggles the ring light.
    pub fn set_ring_light(&mut self, on: bool) -> Result<(), TurntableError> {
        self.require_connected()?;
        self.send(CMD_RING_LIGHT, &[u8::from(on)])?;
        self.ring_light = on;
        Ok(())
    }
}

/// Reads a single CR/LF-terminated ASCII response line from `transport`.
fn read_ascii_line<T: Transport>(transport: &mut T, buf: &mut Vec<u8>) -> Result<String, TurntableError> {
    let mut tmp = [0u8; 128];
    for _ in 0..32 {
        if let Some(pos) = buf.iter().position(|&b| b == b'\n' || b == b'\r') {
            let line = String::from_utf8_lossy(&buf[..pos]).trim().to_string();
            let mut drop = pos + 1;
            while drop < buf.len() && (buf[drop] == b'\r' || buf[drop] == b'\n') {
                drop += 1;
            }
            buf.drain(..drop);
            if !line.is_empty() {
                return Ok(line);
            }
        }
        let n = transport.read(&mut tmp)?;
        if n == 0 {
            break;
        }
        buf.extend_from_slice(&tmp[..n]);
        if buf.len() > 4096 {
            return Err(TurntableError::Frame("ASCII reply too long".into()));
        }
    }
    if !buf.is_empty() {
        let line = String::from_utf8_lossy(buf).trim().to_string();
        buf.clear();
        if !line.is_empty() {
            return Ok(line);
        }
    }
    Err(TurntableError::Io("timeout reading ASCII line".into()))
}

/// Telemetry parsed from `OK STATUS,TgtVel:...,ActVel:...,Angle:...,TgtPos:...,PWM:...,Volt:...`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MotionStatus {
    pub tgt_vel: f64,
    pub act_vel: f64,
    pub angle: f64,
    pub tgt_pos: f64,
    pub pwm: i32,
    pub volt: f64,
}

impl MotionStatus {
    /// Parses a `OK STATUS,...` reply line.
    pub fn parse(line: &str) -> Result<Self, TurntableError> {
        let body = line
            .trim()
            .strip_prefix("OK STATUS")
            .ok_or_else(|| TurntableError::Frame(format!("unexpected status line: {line}")))?;
        let mut s = MotionStatus::default();
        for part in body.split(',').skip(1) {
            let Some((k, v)) = part.split_once(':') else { continue };
            let v = v.trim();
            match k.trim() {
                "TgtVel" => s.tgt_vel = v.parse().map_err(|_| TurntableError::Frame("bad TgtVel".into()))?,
                "ActVel" => s.act_vel = v.parse().map_err(|_| TurntableError::Frame("bad ActVel".into()))?,
                "Angle" => s.angle = v.parse().map_err(|_| TurntableError::Frame("bad Angle".into()))?,
                "TgtPos" => s.tgt_pos = v.parse().map_err(|_| TurntableError::Frame("bad TgtPos".into()))?,
                "PWM" => s.pwm = v.parse().map_err(|_| TurntableError::Frame("bad PWM".into()))?,
                "Volt" => s.volt = v.parse().map_err(|_| TurntableError::Frame("bad Volt".into()))?,
                _ => {}
            }
        }
        Ok(s)
    }
}

/// ASCII turntable motion controller (`STATUS`, `PV,<pos>,<vel>`, `STOP`, `BLE_NAME,<name>`).
pub struct MotionController<T: Transport> {
    transport: T,
    rx_buf: Vec<u8>,
}

impl<T: Transport> MotionController<T> {
    pub fn new(transport: T) -> Self {
        Self { transport, rx_buf: Vec::new() }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn command(&mut self, cmd: &str) -> Result<String, TurntableError> {
        let wire = format!("{cmd}\r\n");
        self.transport.write_all(wire.as_bytes())?;
        read_ascii_line(&mut self.transport, &mut self.rx_buf)
    }

    pub fn status(&mut self) -> Result<MotionStatus, TurntableError> {
        let line = self.command("STATUS")?;
        MotionStatus::parse(&line)
    }

    pub fn move_to(&mut self, pos_deg: f64, vel_dps: f64) -> Result<String, TurntableError> {
        let line = self.command(&format!("PV,{pos_deg:.3},{vel_dps:.3}"))?;
        if !line.starts_with("OK PV") && !line.starts_with("POS_REACHED") {
            return Err(TurntableError::Frame(format!("unexpected PV reply: {line}")));
        }
        Ok(line)
    }

    pub fn stop(&mut self) -> Result<(), TurntableError> {
        let line = self.command("STOP")?;
        if !line.starts_with("OK STOP") {
            return Err(TurntableError::Frame(format!("unexpected STOP reply: {line}")));
        }
        Ok(())
    }

    pub fn set_ble_name(&mut self, name: &str) -> Result<String, TurntableError> {
        let line = self.command(&format!("BLE_NAME,{name}"))?;
        if !line.starts_with("OK BLE_NAME") {
            return Err(TurntableError::Frame(format!("unexpected BLE_NAME reply: {line}")));
        }
        Ok(line)
    }
}

/// Motor steps per degree of a two-axis turntable.
const STEPS_PER_DEGREE: f64 = 400.0;
/// Speed units per degree per second of a two-axis turntable.
const SPEED_PER_DPS: f64 = 13.0;

/// Motor of a two-axis turntable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    /// Rotation of the platform.
    Rotation,
    /// Inclination of the platform.
    Tilt,
}

impl Axis {
    fn prefix(self) -> &'static str {
        match self {
            Axis::Rotation => "",
            Axis::Tilt => "2",
        }
    }

    /// Reachable angles in degrees.
    pub fn limits(self) -> (f64, f64) {
        match self {
            Axis::Rotation => (-360.0, 360.0),
            Axis::Tilt => (-45.0, 45.0),
        }
    }
}

/// Command text that turns `axis` to `degrees`.
pub fn axis_move(axis: Axis, degrees: f64) -> String {
    let steps = (degrees.abs() * STEPS_PER_DEGREE).round() as i64;
    format!("{}X{}{steps}", axis.prefix(), if degrees > 0.0 { '+' } else { '-' })
}

/// Command text that sets the speed of `axis` in degrees per second.
pub fn axis_speed(axis: Axis, dps: f64) -> String {
    format!("{}V{}", axis.prefix(), (dps.abs() * SPEED_PER_DPS).round() as i64)
}

/// Short-text controller of a two-axis turntable (`X+n`, `2X-n`, `V n`, `S`, `HX0`).
pub struct TwoAxisController<T: Transport> {
    transport: T,
    rx_buf: Vec<u8>,
    cancel: Arc<AtomicBool>,
}

impl<T: Transport> TwoAxisController<T> {
    pub fn new(transport: T) -> Self {
        Self { transport, rx_buf: Vec::new(), cancel: Arc::default() }
    }

    /// Stops the motors and ends a pending move once `flag` becomes true.
    pub fn cancel_with(mut self, flag: Arc<AtomicBool>) -> Self {
        self.cancel = flag;
        self
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn command(&mut self, text: &str) -> Result<String, TurntableError> {
        self.rx_buf.clear();
        self.transport.write_all(text.as_bytes())?;
        // A finished move answers much later than the acknowledgement of a setting.
        for _ in 0..120 {
            if self.cancel.load(Ordering::Relaxed) {
                self.stop()?;
                return Err(TurntableError::Io("stopped".into()));
            }
            match read_ascii_line(&mut self.transport, &mut self.rx_buf) {
                Ok(line) if line.contains("ERR") => return Err(TurntableError::Frame(format!("{text}: {line}"))),
                Ok(line) if line.contains("OK") => return Ok(line),
                Ok(_) => continue,
                Err(TurntableError::Io(m)) if m.starts_with("timeout") => continue,
                Err(e) => return Err(e),
            }
        }
        Err(TurntableError::Io(format!("{text}: no answer from the turntable")))
    }

    /// Sets the speed of one axis in degrees per second.
    pub fn set_speed(&mut self, axis: Axis, dps: f64) -> Result<(), TurntableError> {
        if !(dps > 0.0 && dps <= 60.0) {
            return Err(TurntableError::Frame("speed must be between 0 and 60 deg/s".into()));
        }
        self.command(&axis_speed(axis, dps)).map(drop)
    }

    /// Turns one axis to an angle and waits for the answer.
    pub fn move_to(&mut self, axis: Axis, degrees: f64) -> Result<(), TurntableError> {
        let (low, high) = axis.limits();
        if !(low..=high).contains(&degrees) {
            return Err(TurntableError::Frame(format!("angle must be between {low} and {high} degrees")));
        }
        self.command(&axis_move(axis, degrees)).map(drop)
    }

    /// Stops both motors.
    pub fn stop(&mut self) -> Result<(), TurntableError> {
        let first = self.transport.write_all(b"S");
        self.transport.write_all(b"2S")?;
        first
    }

    /// Sends both axes to their zero position.
    pub fn home(&mut self) -> Result<(), TurntableError> {
        self.command("HX0")?;
        self.command("2HX0").map(drop)
    }
}

/// A named list of platform poses visited in order while scanning.
#[derive(Debug, Clone, PartialEq)]
pub struct Course {
    pub name: String,
    /// Tilt and rotation of each stop, in degrees.
    pub stops: Vec<[f64; 2]>,
    pub rotation_dps: f64,
    pub tilt_dps: f64,
}

impl Course {
    /// Full turns at three inclinations: general purpose.
    pub fn rings() -> Self {
        let stops = [-30.0, 0.0, 30.0].iter().flat_map(|&tilt| [[tilt, 0.0], [tilt, 360.0]]).collect();
        Self { name: "Rings".into(), stops, rotation_dps: 12.0, tilt_dps: 12.0 }
    }

    /// Rocking at three sides: reaches the top and undercuts.
    pub fn arcs() -> Self {
        let stops = [0.0, 120.0, 240.0].iter().flat_map(|&turn| [[-45.0, turn], [45.0, turn]]).collect();
        Self { name: "Arcs".into(), stops, rotation_dps: 12.0, tilt_dps: 12.0 }
    }

    /// Reads `tilt,rotation` pairs separated by spaces or semicolons.
    pub fn parse(name: &str, text: &str) -> Result<Self, String> {
        let mut stops = Vec::new();
        for pair in text.split(|c: char| c == ';' || c.is_whitespace()).filter(|p| !p.is_empty()) {
            let (tilt, turn) = pair.split_once(',').ok_or_else(|| format!("expected tilt,rotation: {pair}"))?;
            let stop = [tilt, turn].map(|v| v.trim().parse::<f64>());
            let [Ok(tilt), Ok(turn)] = stop else { return Err(format!("invalid angles: {pair}")) };
            for (axis, value) in [(Axis::Tilt, tilt), (Axis::Rotation, turn)] {
                let (low, high) = axis.limits();
                if !(low..=high).contains(&value) {
                    return Err(format!("{pair}: angles must stay between {low} and {high}"));
                }
            }
            stops.push([tilt, turn]);
        }
        if stops.is_empty() {
            return Err("a course needs at least one stop".into());
        }
        Ok(Self { name: name.into(), stops, rotation_dps: 12.0, tilt_dps: 12.0 })
    }

    /// Text accepted by `parse`.
    pub fn to_text(&self) -> String {
        self.stops.iter().map(|[tilt, turn]| format!("{tilt},{turn}")).collect::<Vec<_>>().join("; ")
    }

    /// Visits every stop. `step` is told the index of the next stop and returns
    /// false to end early; the motors are then stopped.
    pub fn run<T: Transport>(&self, table: &mut TwoAxisController<T>, mut step: impl FnMut(usize) -> bool) -> Result<bool, TurntableError> {
        table.set_speed(Axis::Rotation, self.rotation_dps)?;
        table.set_speed(Axis::Tilt, self.tilt_dps)?;
        let mut at: Option<[f64; 2]> = None;
        for (index, &stop) in self.stops.iter().enumerate() {
            if !step(index) {
                table.stop()?;
                return Ok(false);
            }
            for (slot, axis) in [(0, Axis::Tilt), (1, Axis::Rotation)] {
                if at.is_none_or(|old| old[slot] != stop[slot]) {
                    table.move_to(axis, stop[slot])?;
                }
            }
            at = Some(stop);
        }
        Ok(true)
    }
}

/// Serial AT-command accessory/ring-light controller (`AT+BLEBOND?`, `AT+VOLD`, `AT+VOLU`, `AT+GPIO1..3`).
pub struct AccessoryController<T: Transport> {
    transport: T,
    rx_buf: Vec<u8>,
}

impl<T: Transport> AccessoryController<T> {
    pub fn new(transport: T) -> Self {
        Self { transport, rx_buf: Vec::new() }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn at(&mut self, cmd: &str) -> Result<String, TurntableError> {
        let wire = format!("{cmd}\r\n");
        self.transport.write_all(wire.as_bytes())?;
        read_ascii_line(&mut self.transport, &mut self.rx_buf)
    }

    pub fn query_ble_bond(&mut self) -> Result<String, TurntableError> {
        self.at("AT+BLEBOND?")
    }

    pub fn volume_down(&mut self) -> Result<String, TurntableError> {
        self.at("AT+VOLD")
    }

    pub fn volume_up(&mut self) -> Result<String, TurntableError> {
        self.at("AT+VOLU")
    }

    pub fn set_gpio(&mut self, pin: u8, high: bool) -> Result<String, TurntableError> {
        if !(1..=3).contains(&pin) {
            return Err(TurntableError::Frame("GPIO pin must be 1..=3".into()));
        }
        let state = if high { "HIGH" } else { "LOW" };
        self.at(&format!("AT+GPIO{pin}={state}"))
    }

    pub fn query_mac(&mut self) -> Result<String, TurntableError> {
        self.at("AT+MAC?")
    }

    pub fn query_name(&mut self) -> Result<String, TurntableError> {
        self.at("AT+NAME?")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A mock transport that records written frames and replays queued reads.
    struct MockTransport {
        written: Vec<Vec<u8>>,
        replies: std::collections::VecDeque<Vec<u8>>,
    }

    impl MockTransport {
        fn new() -> Self {
            MockTransport { written: Vec::new(), replies: std::collections::VecDeque::new() }
        }
        fn queue(&mut self, bytes: Vec<u8>) {
            self.replies.push_back(bytes);
        }
    }

    impl Transport for MockTransport {
        fn write_all(&mut self, data: &[u8]) -> Result<(), TurntableError> {
            self.written.push(data.to_vec());
            Ok(())
        }
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, TurntableError> {
            let r = self.replies.pop_front().ok_or_else(|| TurntableError::Io("no reply".into()))?;
            let n = r.len().min(buf.len());
            buf[..n].copy_from_slice(&r[..n]);
            Ok(n)
        }
    }

    fn status_reply(s: Status) -> Vec<u8> {
        encode_command(CMD_STATUS, &s.to_payload())
    }

    #[test]
    fn frame_round_trip_and_checksum() {
        let f = encode_command(CMD_SET_STEP, &3000u16.to_le_bytes());
        assert_eq!(f[0], SYNC0);
        assert_eq!(f[1], SYNC1);
        let (cmd, payload, used) = parse_frame(&f).unwrap();
        assert_eq!(cmd, CMD_SET_STEP);
        assert_eq!(payload, 3000u16.to_le_bytes());
        assert_eq!(used, f.len());
        let mut bad = f.clone();
        let last = bad.len() - 1;
        bad[last] ^= 0xff;
        assert!(parse_frame(&bad).is_err());
        assert!(parse_frame(&[0, 1, 2]).is_err());
        let mut wrong_sync = f.clone();
        wrong_sync[0] = 0;
        assert!(parse_frame(&wrong_sync).is_err());
    }

    #[test]
    fn status_payload_round_trip() {
        let s = Status { connected: true, running: true, ring_light: false, speed: 7, step: 1234 };
        let back = Status::from_payload(&s.to_payload()).unwrap();
        assert_eq!(back, s);
        assert!(Status::from_payload(&[0; 3]).is_err());
    }

    #[test]
    fn poll_then_command_flow() {
        let mut mock = MockTransport::new();
        mock.queue(status_reply(Status { connected: true, running: false, ring_light: false, speed: 0, step: 0 }));
        let mut c = Controller::new(mock);
        assert!(!c.is_connected());
        // commands before connect are refused
        assert_eq!(c.start(), Err(TurntableError::NotConnected));
        let s = c.poll_status().unwrap();
        assert!(s.connected);
        assert!(c.is_connected());
        c.set_speed(5).unwrap();
        c.set_step(9000).unwrap();
        c.start().unwrap();
        c.set_ring_light(true).unwrap();
        c.stop().unwrap();
        assert!(c.is_running() == false);
        assert!(c.ring_light());
        assert_eq!(c.speed(), 5);
        assert_eq!(c.step(), 9000);
        let w = &c.transport().written;
        // query + speed + step + start + ring + stop
        assert_eq!(w.len(), 6);
        assert_eq!(w[0][2], CMD_QUERY);
        assert_eq!(w[1][2], CMD_SET_SPEED);
        assert_eq!(w[1][4], 5);
        assert_eq!(w[2][2], CMD_SET_STEP);
        assert_eq!(w[3][2], CMD_START);
        assert_eq!(w[4][2], CMD_RING_LIGHT);
        assert_eq!(w[4][4], 1);
        assert_eq!(w[5][2], CMD_STOP);
    }

    #[test]
    fn poll_rejects_wrong_reply() {
        let mut mock = MockTransport::new();
        mock.queue(encode_command(CMD_SET_SPEED, &[1]));
        let mut c = Controller::new(mock);
        assert!(c.poll_status().is_err());
    }

    #[test]
    fn two_axis_commands_use_motor_steps() {
        assert_eq!(axis_move(Axis::Rotation, 360.0), "X+144000");
        assert_eq!(axis_move(Axis::Tilt, -30.0), "2X-12000");
        assert_eq!(axis_speed(Axis::Rotation, 12.0), "V156");
        assert_eq!(axis_speed(Axis::Tilt, 12.0), "2V156");
    }

    #[test]
    fn a_course_moves_only_the_axes_that_change() {
        let mut mock = MockTransport::new();
        for _ in 0..6 {
            mock.queue(b"OK\r\n".to_vec());
        }
        let mut table = TwoAxisController::new(mock);
        let course = Course::parse("test", "10,0; 10,90").unwrap();
        assert_eq!(Course::parse("test", &course.to_text()).unwrap(), course);
        assert!(course.run(&mut table, |_| true).unwrap());
        let sent: Vec<_> = table.transport().written.iter().map(|w| String::from_utf8_lossy(w).into_owned()).collect();
        assert_eq!(sent, ["V156", "2V156", "2X+4000", "X-0", "X+36000"]);
    }

    #[test]
    fn courses_and_moves_respect_the_limits() {
        assert!(Course::parse("x", "50,0").is_err());
        assert!(Course::parse("x", "").is_err());
        assert_eq!(Course::rings().stops.len(), 6);
        let mut mock = MockTransport::new();
        mock.queue(b"ERR\r\n".to_vec());
        let mut table = TwoAxisController::new(mock);
        assert!(table.move_to(Axis::Tilt, 46.0).is_err());
        assert!(table.move_to(Axis::Tilt, 5.0).is_err(), "an error reply is reported");
    }
}
