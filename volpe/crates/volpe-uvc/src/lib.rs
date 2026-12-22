//! Linux UVC access for Volpe Studio.
//!
//! - [`discover`]: finds V4L2 capture nodes by USB vendor and product id through sysfs.
//! - [`find_xu_unit_id`]: finds an extension unit id in the raw USB descriptors.
//! - [`xu_query`]: UVC extension unit control query (`UVCIOC_CTRL_QUERY`).
//! - [`read_sonix_flash`] / [`read_fox_serial`]: Sonix serial flash reads.

use std::fs;
use std::io;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use volpe_core::sonix;

/// UVC request code `SET_CUR`.
pub const UVC_SET_CUR: u8 = 0x01;
/// UVC request code `GET_CUR`.
pub const UVC_GET_CUR: u8 = 0x81;

/// A V4L2 capture node that belongs to a USB video interface.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VideoDevice {
    /// Device node, for example `/dev/video2`.
    pub node: PathBuf,
    /// USB vendor id.
    pub vid: u16,
    /// USB product id.
    pub pid: u16,
    /// sysfs directory of the USB device (holds `idVendor`, `descriptors`, ...).
    pub usb_dir: PathBuf,
    /// Value of the sysfs `index` attribute (0 for the image capture node).
    pub index: u32,
}

fn read_trim(p: &Path) -> Option<String> {
    fs::read_to_string(p).ok().map(|s| s.trim().to_string())
}

fn read_hex_u16(p: &Path) -> Option<u16> {
    u16::from_str_radix(&read_trim(p)?, 16).ok()
}

/// Lists V4L2 nodes under `sysfs_root` (normally `/sys/class/video4linux`) whose USB device
/// matches `vid` and, if given, `pid`. Only nodes with `index == 0` are returned.
pub fn discover_in(sysfs_root: &Path, vid: u16, pid: Option<u16>) -> io::Result<Vec<VideoDevice>> {
    let mut out = Vec::new();
    for entry in fs::read_dir(sysfs_root)? {
        let entry = entry?;
        let name = entry.file_name().to_string_lossy().to_string();
        if !name.starts_with("video") {
            continue;
        }
        let dir = entry.path();
        let index: u32 = match read_trim(&dir.join("index")) {
            Some(s) => match s.parse() {
                Ok(v) => v,
                Err(_) => continue,
            },
            None => 0,
        };
        if index != 0 {
            continue;
        }
        // device -> USB interface directory; its parent is the USB device directory.
        let Ok(iface) = fs::canonicalize(dir.join("device")) else { continue };
        let Some(usb_dir) = iface.parent().map(Path::to_path_buf) else { continue };
        let (Some(v), Some(p)) = (
            read_hex_u16(&usb_dir.join("idVendor")),
            read_hex_u16(&usb_dir.join("idProduct")),
        ) else {
            continue;
        };
        if v != vid || pid.is_some_and(|want| want != p) {
            continue;
        }
        out.push(VideoDevice { node: PathBuf::from("/dev").join(&name), vid: v, pid: p, usb_dir, index });
    }
    out.sort_by(|a, b| a.node.cmp(&b.node));
    Ok(out)
}

/// [`discover_in`] on `/sys/class/video4linux`.
pub fn discover(vid: u16, pid: Option<u16>) -> io::Result<Vec<VideoDevice>> {
    discover_in(Path::new("/sys/class/video4linux"), vid, pid)
}

/// Finds the `bUnitID` of the UVC extension unit with GUID `guid` in raw USB descriptors
/// (the sysfs `descriptors` file of the USB device).
pub fn find_xu_unit_id(descriptors: &[u8], guid: &[u8; 16]) -> Option<u8> {
    let mut i = 0usize;
    while i + 2 <= descriptors.len() {
        let len = usize::from(descriptors[i]);
        if len < 2 || i + len > descriptors.len() {
            break;
        }
        let d = &descriptors[i..i + len];
        // CS_INTERFACE (0x24), VC_EXTENSION_UNIT (0x06): bUnitID at 3, GUID at 4..20.
        if len >= 20 && d[1] == 0x24 && d[2] == 0x06 && &d[4..20] == guid {
            return Some(d[3]);
        }
        i += len;
    }
    None
}

/// Kernel `struct uvc_xu_control_query`.
#[repr(C)]
#[derive(Debug)]
pub struct UvcXuControlQuery {
    /// Extension unit id.
    pub unit: u8,
    /// Control selector.
    pub selector: u8,
    /// UVC request code.
    pub query: u8,
    /// Data size in bytes.
    pub size: u16,
    /// Data buffer.
    pub data: *mut u8,
}

/// `_IOWR('u', 0x21, struct uvc_xu_control_query)`.
pub const UVCIOC_CTRL_QUERY: libc::c_ulong =
    0xc000_7521 | ((std::mem::size_of::<UvcXuControlQuery>() as libc::c_ulong) << 16);

/// Runs one extension unit query on an open V4L2 node.
pub fn xu_query(fd: &impl AsRawFd, unit: u8, selector: u8, query: u8, data: &mut [u8]) -> io::Result<()> {
    let size = u16::try_from(data.len()).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    let mut q = UvcXuControlQuery { unit, selector, query, size, data: data.as_mut_ptr() };
    // SAFETY: `q` points to a live buffer of `size` bytes for the duration of the call.
    let r = unsafe { libc::ioctl(fd.as_raw_fd(), UVCIOC_CTRL_QUERY as _, &mut q as *mut UvcXuControlQuery) };
    if r < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

/// Reads `len` bytes of the Sonix serial flash at `addr` (see [`volpe_core::sonix`]).
pub fn read_sonix_flash(fd: &impl AsRawFd, unit: u8, addr: u32, len: usize) -> io::Result<Vec<u8>> {
    let mut out = Vec::with_capacity(len);
    for (a, n) in sonix::flash_read_chunks(addr, len) {
        let mut req = sonix::flash_read_request(a, n);
        xu_query(fd, unit, sonix::FLASH_CTRL_SELECTOR, UVC_SET_CUR, &mut req)?;
        let mut resp = [0u8; sonix::XU_FLASH_LEN];
        xu_query(fd, unit, sonix::FLASH_CTRL_SELECTOR, UVC_GET_CUR, &mut resp)?;
        out.extend_from_slice(sonix::flash_read_payload(&resp, n));
    }
    Ok(out)
}

/// USB serial number string of a device (sysfs `serial`, from the `iSerial` descriptor).
/// Returns `None` when the attribute is missing or empty.
pub fn usb_serial(usb_dir: &Path) -> Option<String> {
    read_trim(&usb_dir.join("serial")).filter(|s| !s.is_empty())
}

fn read_flash_serial(cam_a: &VideoDevice) -> io::Result<Option<String>> {
    let desc = fs::read(cam_a.usb_dir.join("descriptors"))?;
    let unit = find_xu_unit_id(&desc, &sonix::SONIX_SYS_XU_GUID)
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "Sonix extension unit not found"))?;
    let f = fs::OpenOptions::new().read(true).write(true).open(&cam_a.node)?;
    let raw = read_sonix_flash(&f, unit, sonix::SN_FLASH_ADDR, sonix::SN_LEN)?;
    Ok(sonix::parse_sn(&raw))
}

/// Reads the device serial number of camera A.
///
/// The Sonix flash at [`sonix::SN_FLASH_ADDR`] is tried first. When it is blank or cannot be
/// read, the USB `iSerial` string is used: some units keep the serial number only there
/// (flash blank at that address on both cameras). Returns `Ok(None)` when neither source
/// holds a serial number, and the flash error when the flash fails and no USB serial exists.
pub fn read_fox_serial(cam_a: &VideoDevice) -> io::Result<Option<String>> {
    match read_flash_serial(cam_a) {
        Ok(Some(sn)) => Ok(Some(sn)),
        Ok(None) => Ok(usb_serial(&cam_a.usb_dir)),
        Err(e) => usb_serial(&cam_a.usb_dir).map_or(Err(e), |sn| Ok(Some(sn))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ioctl_layout() {
        assert_eq!(std::mem::size_of::<UvcXuControlQuery>(), 16);
        let dir = 3u64 << 30;
        let size = (std::mem::size_of::<UvcXuControlQuery>() as u64) << 16;
        assert_eq!(dir | size | (u64::from(b'u') << 8) | 0x21, UVCIOC_CTRL_QUERY as u64);
    }

    #[test]
    fn xu_unit_in_descriptors() {
        let mut d = vec![9u8, 2, 0, 0, 1, 1, 0, 0x80, 0xfa]; // configuration descriptor
        d.extend_from_slice(&[9, 4, 0, 0, 1, 0x0e, 1, 0, 0]); // VideoControl interface
        let mut xu = vec![26u8, 0x24, 0x06, 3];
        xu.extend_from_slice(&sonix::SONIX_SYS_XU_GUID);
        xu.extend_from_slice(&[24, 1, 2, 2, 0xff, 0xff]);
        d.extend_from_slice(&xu);
        assert_eq!(find_xu_unit_id(&d, &sonix::SONIX_SYS_XU_GUID), Some(3));
        assert_eq!(find_xu_unit_id(&d, &[0u8; 16]), None);
        assert_eq!(find_xu_unit_id(&[0, 1, 2], &sonix::SONIX_SYS_XU_GUID), None);
    }

    #[test]
    fn sysfs_discovery() {
        let root = std::env::temp_dir().join(format!("volpe-uvc-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        let usb = root.join("devices/usb1/1-2");
        for (video, iface, idx) in [("video0", "1-2:1.0", "0"), ("video1", "1-2:1.0", "1")] {
            let ifd = usb.join(iface);
            fs::create_dir_all(&ifd).unwrap();
            let v = root.join("class").join(video);
            fs::create_dir_all(&v).unwrap();
            fs::write(v.join("index"), idx).unwrap();
            let _ = std::os::unix::fs::symlink(&ifd, v.join("device"));
        }
        fs::write(usb.join("idVendor"), "0c45\n").unwrap();
        fs::write(usb.join("idProduct"), "636a\n").unwrap();
        let found = discover_in(&root.join("class"), 0x0c45, Some(0x636a)).unwrap();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].node, PathBuf::from("/dev/video0"));
        assert_eq!(found[0].pid, 0x636a);
        assert!(discover_in(&root.join("class"), 0x0c45, Some(0x636b)).unwrap().is_empty());
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn usb_serial_attribute() {
        let root = std::env::temp_dir().join(format!("volpe-uvc-serial-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();
        assert_eq!(usb_serial(&root), None);
        fs::write(root.join("serial"), "\n").unwrap();
        assert_eq!(usb_serial(&root), None);
        fs::write(root.join("serial"), "JMM8000001\n").unwrap();
        assert_eq!(usb_serial(&root).as_deref(), Some("JMM8000001"));
        fs::remove_dir_all(&root).unwrap();
    }
}
