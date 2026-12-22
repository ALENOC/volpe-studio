//! Linux serial (termios) transport and sysfs USB-serial port discovery.

use std::fs;
use std::io::{self, Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use volpe_core::turntable::{Transport, TurntableError};

/// Common WCH CH343 USB-serial vendor/product ID used by scanner accessories and turntables.
pub const CH343_VID: u16 = 0x1a86;
pub const CH343_PID: u16 = 0x55d3;

/// Discovered USB serial port under Linux sysfs (`/sys/class/tty`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SerialPortInfo {
    pub node: PathBuf,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
    pub product: Option<String>,
}

fn read_trim(p: &Path) -> Option<String> {
    fs::read_to_string(p).ok().map(|s| s.trim().to_owned()).filter(|s| !s.is_empty())
}

fn read_hex_u16(p: &Path) -> Option<u16> {
    u16::from_str_radix(&read_trim(p)?, 16).ok()
}

/// Discovers USB-backed `ttyACM*` / `ttyUSB*` serial ports under `sysfs_root`.
pub fn discover_in(sysfs_root: &Path) -> io::Result<Vec<SerialPortInfo>> {
    let mut out = Vec::new();
    for entry in fs::read_dir(sysfs_root)? {
        let entry = entry?;
        let name = entry.file_name().to_string_lossy().into_owned();
        if !name.starts_with("ttyUSB") && !name.starts_with("ttyACM") {
            continue;
        }
        let dev_link = entry.path().join("device");
        let Ok(iface) = fs::canonicalize(&dev_link) else { continue };
        let usb_dir = iface.parent();
        let vid = usb_dir.and_then(|d| read_hex_u16(&d.join("idVendor")));
        let pid = usb_dir.and_then(|d| read_hex_u16(&d.join("idProduct")));
        let product = usb_dir.and_then(|d| read_trim(&d.join("product")));
        out.push(SerialPortInfo {
            node: PathBuf::from("/dev").join(name),
            vid,
            pid,
            product,
        });
    }
    out.sort_by(|a, b| a.node.cmp(&b.node));
    Ok(out)
}

/// Discovers USB serial ports on `/sys/class/tty`.
pub fn discover() -> io::Result<Vec<SerialPortInfo>> {
    discover_in(Path::new("/sys/class/tty"))
}

fn baud_flag(baud: u32) -> Result<libc::speed_t, TurntableError> {
    Ok(match baud {
        9600 => libc::B9600,
        19200 => libc::B19200,
        38400 => libc::B38400,
        57600 => libc::B57600,
        115200 => libc::B115200,
        _ => return Err(TurntableError::Io(format!("unsupported baud rate {baud}"))),
    })
}

/// Raw 8N1 Linux termios serial transport implementing [`Transport`].
pub struct SerialTransport {
    file: fs::File,
}

impl SerialTransport {
    /// Opens `path` at `baud` (e.g. `115200` or `9600`) in raw 8N1 mode with a 1s read timeout.
    pub fn open(path: &Path, baud: u32) -> Result<Self, TurntableError> {
        let speed = baud_flag(baud)?;
        let file = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOCTTY)
            .open(path)
            .map_err(|e| TurntableError::Io(format!("{}: {e}", path.display())))?;
        let fd = file.as_raw_fd();
        // SAFETY: `fd` is a live open tty file descriptor and `tio` is valid initialized memory.
        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(fd, &mut tio) != 0 {
                return Err(TurntableError::Io(io::Error::last_os_error().to_string()));
            }
            libc::cfmakeraw(&mut tio);
            tio.c_cflag |= libc::CLOCAL | libc::CREAD | libc::CS8;
            tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CRTSCTS);
            tio.c_cc[libc::VMIN] = 0;
            tio.c_cc[libc::VTIME] = 10; // 1.0 s timeout in deciseconds
            libc::cfsetispeed(&mut tio, speed);
            libc::cfsetospeed(&mut tio, speed);
            if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
                return Err(TurntableError::Io(io::Error::last_os_error().to_string()));
            }
        }
        Ok(Self { file })
    }
}

impl Transport for SerialTransport {
    fn write_all(&mut self, data: &[u8]) -> Result<(), TurntableError> {
        self.file.write_all(data).map_err(|e| TurntableError::Io(e.to_string()))?;
        self.file.flush().map_err(|e| TurntableError::Io(e.to_string()))
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TurntableError> {
        self.file.read(buf).map_err(|e| TurntableError::Io(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sysfs_tty_discovery() {
        let root = std::env::temp_dir().join(format!("volpe-serial-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let usb = root.join("devices/usb1/1-3");
        let iface = usb.join("1-3:1.0");
        fs::create_dir_all(&iface).unwrap();
        let tty = root.join("class/ttyACM0");
        fs::create_dir_all(&tty).unwrap();
        let _ = std::os::unix::fs::symlink(&iface, tty.join("device"));
        fs::write(usb.join("idVendor"), "1a86\n").unwrap();
        fs::write(usb.join("idProduct"), "55d3\n").unwrap();
        fs::write(usb.join("product"), "USB Single Serial\n").unwrap();

        let ports = discover_in(&root.join("class")).unwrap();
        assert_eq!(ports.len(), 1);
        assert_eq!(ports[0].node, PathBuf::from("/dev/ttyACM0"));
        assert_eq!(ports[0].vid, Some(CH343_VID));
        assert_eq!(ports[0].pid, Some(CH343_PID));
        assert_eq!(ports[0].product.as_deref(), Some("USB Single Serial"));
        fs::remove_dir_all(&root).unwrap();
    }
}
