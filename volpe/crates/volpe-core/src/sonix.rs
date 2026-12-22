//! Sonix UVC bridge: serial flash access through the Sonix system extension unit.
//!
//! On Linux each chunk (at most 8 bytes) is read with two UVC extension unit queries on the
//! unit whose GUID is [`SONIX_SYS_XU_GUID`] (ioctl `UVCIOC_CTRL_QUERY`):
//! 1. `SET_CUR` on selector [`FLASH_CTRL_SELECTOR`] with the 11-byte request from
//!    [`flash_read_request`];
//! 2. `GET_CUR` of 11 bytes on the same selector; the data starts at offset 3
//!    ([`flash_read_payload`]).

/// GUID of the Sonix system extension unit {28f03370-6311-4a2e-ba2c-6890eb334016},
/// in the byte order used by UVC descriptors.
pub const SONIX_SYS_XU_GUID: [u8; 16] = [
    0x70, 0x33, 0xf0, 0x28, 0x11, 0x63, 0x2e, 0x4a, 0xba, 0x2c, 0x68, 0x90, 0xeb, 0x33, 0x40, 0x16,
];

/// Extension unit selector of the serial flash control.
pub const FLASH_CTRL_SELECTOR: u8 = 3;

/// Size of the flash control request and response.
pub const XU_FLASH_LEN: usize = 11;

/// Flash address of the device serial number.
pub const SN_FLASH_ADDR: u32 = 0x1F100;

/// Length of the device serial number in flash.
pub const SN_LEN: usize = 10;

/// USB vendor id of Sonix.
pub const SONIX_VID: u16 = 0x0c45;

/// USB product id of Fox / Moose Lite camera A (the one holding the serial number).
pub const FOX_CAMERA_A_PID: u16 = 0x636a;

/// USB product id of Fox / Moose Lite camera B.
pub const FOX_CAMERA_B_PID: u16 = 0x636b;

/// Largest number of bytes read by one request.
pub const MAX_CHUNK: u8 = 8;

/// Builds the `SET_CUR` request that selects `len` bytes (1..=8) at flash address `addr`.
///
/// Addresses map to banks `0x80` (`< 0x10000`), `0x90` (`< 0x20000`), `0xA0` (`< 0x30000`),
/// and `0xB0` (`>= 0x30000`) with the low 16 bits in little-endian order.
/// Panics if `len` is 0 or greater than 8.
pub fn flash_read_request(addr: u32, len: u8) -> [u8; XU_FLASH_LEN] {
    assert!(
        (1..=MAX_CHUNK).contains(&len),
        "flash read length must be 1..=8, got {len}"
    );
    let bank: u8 = if addr < 0x10000 {
        0x80
    } else if addr < 0x20000 {
        0x90
    } else if addr < 0x30000 {
        0xA0
    } else {
        0xB0
    };
    let mut req = [0u8; XU_FLASH_LEN];
    req[0] = (addr & 0xff) as u8;
    req[1] = ((addr >> 8) & 0xff) as u8;
    req[2] = bank | len;
    req
}

/// Splits a read of `len` bytes at `addr` into `(address, length)` chunks of at most 8 bytes.
pub fn flash_read_chunks(addr: u32, len: usize) -> Vec<(u32, u8)> {
    let mut out = Vec::with_capacity(len.div_ceil(usize::from(MAX_CHUNK)));
    let mut done = 0usize;
    while done < len {
        let n = (len - done).min(usize::from(MAX_CHUNK));
        out.push((addr + done as u32, n as u8));
        done += n;
    }
    out
}

/// Data bytes of a `GET_CUR` response for a request of `len` bytes (clamped to [`MAX_CHUNK`]).
pub fn flash_read_payload(resp: &[u8; XU_FLASH_LEN], len: u8) -> &[u8] {
    let n = usize::from(len.min(MAX_CHUNK));
    &resp[3..3 + n]
}

/// Serial number from the raw flash bytes: `None` when the flash is blank (all 0xFF) or empty.
pub fn parse_sn(raw: &[u8]) -> Option<String> {
    if raw.iter().all(|&b| b == 0xFF) {
        return None;
    }
    let s = String::from_utf8_lossy(raw);
    let s = s.trim_end_matches('\0');
    if s.is_empty() {
        None
    } else {
        Some(s.to_string())
    }
}
