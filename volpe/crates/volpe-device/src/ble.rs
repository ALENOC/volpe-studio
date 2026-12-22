//! Bluetooth Low Energy turntables through the BlueZ system service.

use std::{io, time::{Duration, Instant}};

use volpe_core::turntable::{Transport, TurntableError, NUS_RX_CHAR_UUID, NUS_TX_CHAR_UUID};

use crate::dbus::{options, Bus, Value};

const SERVICE: &str = "org.bluez";
const ADAPTER: &str = "org.bluez.Adapter1";
const DEVICE: &str = "org.bluez.Device1";
const CHARACTERISTIC: &str = "org.bluez.GattCharacteristic1";
const PROPERTIES: &str = "org.freedesktop.DBus.Properties";
const SHORT: Duration = Duration::from_secs(5);
/// Payload of one write that every device accepts.
const CHUNK: usize = 20;

/// A Bluetooth device in reach or already known.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BleDevice {
    path: String,
    pub name: String,
    pub address: String,
    /// Signal strength in dBm, when the device was just seen.
    pub rssi: Option<i16>,
}

fn objects(bus: &mut Bus) -> io::Result<Value> {
    bus.call(SERVICE, "/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects", &[], SHORT)
        .map_err(|e| io::Error::new(e.kind(), format!("Bluetooth service: {e}")))?
        .into_iter().next().ok_or_else(|| io::Error::other("empty answer from the Bluetooth service"))
}

/// Object path and properties of every object with `interface`.
fn with_interface<'a>(objects: &'a Value, interface: &'a str) -> impl Iterator<Item = (&'a str, &'a Value)> {
    objects.items().iter().filter_map(move |entry| match entry {
        Value::Entry(path, interfaces) => Some((path.text()?, interfaces.get(interface)?)),
        _ => None,
    })
}

fn devices(objects: &Value) -> Vec<BleDevice> {
    let mut found: Vec<_> = with_interface(objects, DEVICE).filter_map(|(path, p)| {
        let address = p.get("Address")?.text()?.to_owned();
        let name = p.get("Name").or_else(|| p.get("Alias")).and_then(Value::text).unwrap_or(&address).to_owned();
        Some(BleDevice { path: path.into(), name, address, rssi: p.get("RSSI").and_then(Value::number).map(|v| v as i16) })
    }).collect();
    // Unnamed devices repeat the address with dashes: list them last.
    found.sort_by_key(|d| (d.name.replace('-', ":") == d.address, d.rssi.map_or(200, |r| -i32::from(r)), d.name.clone()));
    found
}

/// Searches for devices during `duration`. Fails when Bluetooth is off or missing.
pub fn scan(duration: Duration) -> io::Result<Vec<BleDevice>> {
    let mut bus = Bus::system()?;
    let all = objects(&mut bus)?;
    let adapter = with_interface(&all, ADAPTER).map(|(path, p)| (path.to_owned(), p.get("Powered").and_then(Value::flag) == Some(true)))
        .max_by_key(|(_, on)| *on);
    let Some((adapter, on)) = adapter else {
        return Err(io::Error::new(io::ErrorKind::NotFound, "this computer has no Bluetooth adapter"));
    };
    if !on {
        return Err(io::Error::other("Bluetooth is turned off: enable it in the system settings"));
    }
    let filter = options(&[("Transport", Value::Str("le".into()))]);
    bus.call(SERVICE, &adapter, ADAPTER, "SetDiscoveryFilter", &[filter], SHORT)?;
    bus.call(SERVICE, &adapter, ADAPTER, "StartDiscovery", &[], SHORT)?;
    std::thread::sleep(duration);
    let found = objects(&mut bus);
    let _ = bus.call(SERVICE, &adapter, ADAPTER, "StopDiscovery", &[], SHORT);
    Ok(devices(&found?))
}

/// Characteristics used to talk to a device: the one written and the one that answers.
fn channel(objects: &Value, device: &str) -> Option<(String, String)> {
    let own: Vec<_> = with_interface(objects, CHARACTERISTIC).filter(|(path, _)| {
        path.strip_prefix(device).is_some_and(|rest| rest.starts_with('/'))
    }).map(|(path, p)| {
        let uuid = p.get("UUID").and_then(Value::text).unwrap_or_default();
        let flags: Vec<&str> = p.get("Flags").map(|f| f.items().iter().filter_map(Value::text).collect()).unwrap_or_default();
        (path, uuid, flags)
    }).collect();
    let by_uuid = |wanted: &str| own.iter().find(|c| c.1.eq_ignore_ascii_case(wanted)).map(|c| c.0.to_owned());
    if let (Some(rx), Some(tx)) = (by_uuid(NUS_RX_CHAR_UUID), by_uuid(NUS_TX_CHAR_UUID)) {
        return Some((rx, tx));
    }
    // Otherwise take a service that offers both directions, leaving out the
    // standard 16-bit services every device has.
    let custom = |uuid: &str| !uuid.to_ascii_lowercase().starts_with("00002a");
    let writes = |c: &&(&str, &str, Vec<&str>)| custom(c.1) && c.2.iter().any(|f| f.starts_with("write"));
    let answers = |c: &&(&str, &str, Vec<&str>)| custom(c.1) && c.2.iter().any(|f| *f == "notify" || *f == "indicate");
    own.iter().filter(writes).find_map(|w| {
        let service = w.0.rsplit_once('/')?.0;
        let answer = own.iter().filter(answers).find(|a| a.0.rsplit_once('/').map(|s| s.0) == Some(service))?;
        Some((w.0.to_owned(), answer.0.to_owned()))
    })
}

/// Open connection to a device, usable by the turntable controllers.
pub struct BleTransport {
    bus: Bus,
    device: String,
    write: String,
    notify: String,
    pending: Vec<u8>,
}

impl BleTransport {
    /// Connects to the device with this address, seen by a recent `scan` or already paired.
    pub fn connect(address: &str) -> io::Result<Self> {
        let mut bus = Bus::system()?;
        let known = devices(&objects(&mut bus)?);
        let device = known.into_iter().find(|d| d.address.eq_ignore_ascii_case(address))
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, format!("{address} is not in reach: search again")))?.path;
        bus.call(SERVICE, &device, DEVICE, "Connect", &[], Duration::from_secs(25))?;
        // Services appear a moment after the link is up.
        let deadline = Instant::now() + Duration::from_secs(12);
        let (write, notify) = loop {
            let all = objects(&mut bus)?;
            let ready = with_interface(&all, DEVICE).any(|(path, p)| path == device && p.get("ServicesResolved").and_then(Value::flag) == Some(true));
            if let Some(found) = channel(&all, &device).filter(|_| ready) {
                break found;
            }
            if Instant::now() >= deadline {
                let _ = bus.call(SERVICE, &device, DEVICE, "Disconnect", &[], SHORT);
                return Err(io::Error::other("this device does not offer a turntable control channel"));
            }
            std::thread::sleep(Duration::from_millis(300));
        };
        bus.watch(&format!("type='signal',sender='{SERVICE}',interface='{PROPERTIES}',member='PropertiesChanged',path='{notify}'"))?;
        bus.call(SERVICE, &notify, CHARACTERISTIC, "StartNotify", &[], SHORT)?;
        Ok(Self { bus, device, write, notify, pending: Vec::new() })
    }
}

impl Transport for BleTransport {
    fn write_all(&mut self, data: &[u8]) -> Result<(), TurntableError> {
        for part in data.chunks(CHUNK) {
            let bytes = Value::Array("y".into(), part.iter().map(|&b| Value::Byte(b)).collect());
            self.bus.call(SERVICE, &self.write, CHARACTERISTIC, "WriteValue", &[bytes, options(&[])], SHORT)
                .map_err(|e| TurntableError::Io(e.to_string()))?;
        }
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TurntableError> {
        let deadline = Instant::now() + Duration::from_secs(1);
        while self.pending.is_empty() {
            let left = deadline.saturating_duration_since(Instant::now());
            let Some(message) = self.bus.signal(left).map_err(|e| TurntableError::Io(e.to_string()))? else { return Ok(0) };
            if message.path.as_deref() != Some(&self.notify) || message.member.as_deref() != Some("PropertiesChanged") {
                continue;
            }
            if let Some(mut value) = message.body.get(1).and_then(|p| p.get("Value")).and_then(Value::bytes) {
                // Some tables answer without a line end: one notification is one line.
                if !value.ends_with(b"\n") {
                    value.push(b'\n');
                }
                self.pending = value;
            }
        }
        let n = self.pending.len().min(buf.len());
        buf[..n].copy_from_slice(&self.pending[..n]);
        self.pending.drain(..n);
        Ok(n)
    }
}

impl Drop for BleTransport {
    fn drop(&mut self) {
        let _ = self.bus.call(SERVICE, &self.notify, CHARACTERISTIC, "StopNotify", &[], SHORT);
        let _ = self.bus.call(SERVICE, &self.device, DEVICE, "Disconnect", &[], SHORT);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(key: Value, value: Value) -> Value {
        Value::Entry(Box::new(key), Box::new(value))
    }

    fn object(path: &str, interface: &str, properties: &[(&str, Value)]) -> Value {
        let interfaces = Value::Array("{sa{sv}}".into(), vec![entry(Value::Str(interface.into()), options(properties))]);
        entry(Value::Path(path.into()), interfaces)
    }

    fn characteristic(path: &str, uuid: &str, flags: &[&str]) -> Value {
        let flags = Value::Array("s".into(), flags.iter().map(|f| Value::Str((*f).into())).collect());
        object(path, CHARACTERISTIC, &[("UUID", Value::Str(uuid.into())), ("Flags", flags)])
    }

    #[test]
    fn finds_named_devices_and_their_control_channel() {
        let all = Value::Array("{oa{sa{sv}}}".into(), vec![
            object("/hci0/dev_1", DEVICE, &[("Address", Value::Str("11:22".into())), ("Alias", Value::Str("11-22".into()))]),
            object("/hci0/dev_2", DEVICE, &[("Address", Value::Str("33:44".into())), ("Name", Value::Str("MTT2-A1".into())), ("RSSI", Value::I16(-50))]),
            characteristic("/hci0/dev_2/service1/char1", "00002a00-0000-1000-8000-00805f9b34fb", &["write", "notify"]),
            characteristic("/hci0/dev_2/service2/char1", "0000ffe1-0000-1000-8000-00805f9b34fb", &["write-without-response"]),
            characteristic("/hci0/dev_2/service2/char2", "0000ffe2-0000-1000-8000-00805f9b34fb", &["notify"]),
            characteristic("/hci0/dev_22/service2/char2", NUS_RX_CHAR_UUID, &["write"]),
        ]);
        let found = devices(&all);
        assert_eq!(found.iter().map(|d| d.name.as_str()).collect::<Vec<_>>(), ["MTT2-A1", "11-22"]);
        assert_eq!(found[0].rssi, Some(-50));
        let (write, notify) = channel(&all, "/hci0/dev_2").unwrap();
        assert_eq!((write.as_str(), notify.as_str()), ("/hci0/dev_2/service2/char1", "/hci0/dev_2/service2/char2"));
        assert!(channel(&all, "/hci0/dev_1").is_none());
    }

    /// Talks to the real system bus when there is one; needs no Bluetooth device.
    #[test]
    fn reads_the_bluetooth_service_when_present() {
        let Ok(mut bus) = Bus::system() else { return };
        if let Ok(all) = objects(&mut bus) {
            let adapters = with_interface(&all, ADAPTER).count();
            eprintln!("{adapters} adapter(s), {} known device(s)", devices(&all).len());
            assert!(with_interface(&all, ADAPTER).all(|(_, p)| p.get("Address").and_then(Value::text).is_some()));
        }
    }
}
