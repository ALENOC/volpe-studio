//! LAN TCP binary file transfer server/client for companion device uploads.
//!
//! Framing (network big-endian):
//! - `CMD_TOTAL_FILES` (1001): `u16 cmd, u16 payload_len(2), u16 total_files`
//! - `CMD_FILE_CHUNK`  (1002): `u16 cmd, u16 name_len, u32 chunk_len, u64 file_size, u64 offset`
//!   followed by `name_len` UTF-8 filename bytes and `chunk_len` payload bytes.

use std::fs::OpenOptions;
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};

/// Total file count notification command (`TotalFileTransferNumNotify`).
pub const CMD_TOTAL_FILES: u16 = 1001;
/// File data chunk transfer command.
pub const CMD_FILE_CHUNK: u16 = 1002;
/// Default LAN transfer listening port.
pub const DEFAULT_PORT: u16 = 19527;
/// Maximum permitted single-file size (2 GiB).
const MAX_FILE_SIZE: u64 = 2 * 1024 * 1024 * 1024;
/// Maximum permitted single-chunk size (16 MiB).
const MAX_CHUNK_LEN: usize = 16 * 1024 * 1024;

/// Progress / outcome of handling a LAN TCP transfer connection.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TransferReport {
    /// Expected number of files announced by `CMD_TOTAL_FILES`, if sent.
    pub expected_files: Option<u16>,
    /// Files received and written under `dest_dir`.
    pub received_files: Vec<PathBuf>,
    /// Total bytes written across all chunks.
    pub bytes_written: u64,
}

/// Sanitizes an incoming filename so it cannot escape `dest_dir`.
pub fn sanitize_filename(raw: &str) -> io::Result<String> {
    if raw.is_empty() || raw.contains(['/', '\\', '\0']) {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "invalid transfer filename"));
    }
    let name = Path::new(raw)
        .file_name()
        .and_then(|s| s.to_str())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "bad filename"))?;
    if name == "." || name == ".." || name != raw {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "path traversal rejected"));
    }
    Ok(name.to_owned())
}

/// Sends `CMD_TOTAL_FILES` notification over a stream.
pub fn write_total_notify(w: &mut impl Write, count: u16) -> io::Result<()> {
    let mut hdr = [0u8; 6];
    hdr[0..2].copy_from_slice(&CMD_TOTAL_FILES.to_be_bytes());
    hdr[2..4].copy_from_slice(&2u16.to_be_bytes());
    hdr[4..6].copy_from_slice(&count.to_be_bytes());
    w.write_all(&hdr)
}

/// Sends a single file in `CMD_FILE_CHUNK` frames over a stream.
pub fn write_file_chunks(w: &mut impl Write, name: &str, data: &[u8], chunk_size: usize) -> io::Result<()> {
    sanitize_filename(name)?;
    let name_bytes = name.as_bytes();
    let name_len = u16::try_from(name_bytes.len())
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "filename too long"))?;
    let file_size = data.len() as u64;
    let step = chunk_size.max(1).min(MAX_CHUNK_LEN);
    let mut offset = 0u64;
    if data.is_empty() {
        let mut hdr = [0u8; 24];
        hdr[0..2].copy_from_slice(&CMD_FILE_CHUNK.to_be_bytes());
        hdr[2..4].copy_from_slice(&name_len.to_be_bytes());
        hdr[4..8].copy_from_slice(&0u32.to_be_bytes());
        hdr[8..16].copy_from_slice(&0u64.to_be_bytes());
        hdr[16..24].copy_from_slice(&0u64.to_be_bytes());
        w.write_all(&hdr)?;
        w.write_all(name_bytes)?;
        return Ok(());
    }
    for chunk in data.chunks(step) {
        let mut hdr = [0u8; 24];
        hdr[0..2].copy_from_slice(&CMD_FILE_CHUNK.to_be_bytes());
        hdr[2..4].copy_from_slice(&name_len.to_be_bytes());
        hdr[4..8].copy_from_slice(&(chunk.len() as u32).to_be_bytes());
        hdr[8..16].copy_from_slice(&file_size.to_be_bytes());
        hdr[16..24].copy_from_slice(&offset.to_be_bytes());
        w.write_all(&hdr)?;
        w.write_all(name_bytes)?;
        w.write_all(chunk)?;
        offset += chunk.len() as u64;
    }
    Ok(())
}

/// Reads big-endian transfer commands from `stream` until EOF and writes sanitized files to `dest_dir`.
pub fn receive_stream(stream: &mut impl Read, dest_dir: &Path) -> io::Result<TransferReport> {
    std::fs::create_dir_all(dest_dir)?;
    let mut expected_files = None;
    let mut received_files = Vec::new();
    let mut bytes_written = 0u64;

    loop {
        let mut prefix = [0u8; 4];
        match stream.read_exact(&mut prefix) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
        let cmd = u16::from_be_bytes([prefix[0], prefix[1]]);
        let len_or_name = u16::from_be_bytes([prefix[2], prefix[3]]);
        match cmd {
            CMD_TOTAL_FILES => {
                if len_or_name != 2 {
                    return Err(io::Error::new(io::ErrorKind::InvalidData, "bad notify length"));
                }
                let mut buf = [0u8; 2];
                stream.read_exact(&mut buf)?;
                expected_files = Some(u16::from_be_bytes(buf));
            }
            CMD_FILE_CHUNK => {
                let mut rest = [0u8; 20];
                stream.read_exact(&mut rest)?;
                let chunk_len = u32::from_be_bytes([rest[0], rest[1], rest[2], rest[3]]) as usize;
                let file_size = u64::from_be_bytes([rest[4], rest[5], rest[6], rest[7], rest[8], rest[9], rest[10], rest[11]]);
                let offset = u64::from_be_bytes([rest[12], rest[13], rest[14], rest[15], rest[16], rest[17], rest[18], rest[19]]);
                if chunk_len > MAX_CHUNK_LEN || file_size > MAX_FILE_SIZE {
                    return Err(io::Error::new(io::ErrorKind::InvalidData, "chunk or file exceeds limit"));
                }
                if offset.checked_add(chunk_len as u64).is_none_or(|end| end > file_size) {
                    return Err(io::Error::new(io::ErrorKind::InvalidData, "chunk exceeds declared file size"));
                }
                let mut name_buf = vec![0u8; usize::from(len_or_name)];
                stream.read_exact(&mut name_buf)?;
                let raw_name = std::str::from_utf8(&name_buf)
                    .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "filename not UTF-8"))?;
                let safe = sanitize_filename(raw_name)?;
                let mut payload = vec![0u8; chunk_len];
                stream.read_exact(&mut payload)?;

                let out_path = dest_dir.join(&safe);
                let mut file = OpenOptions::new().create(true).write(true).open(&out_path)?;
                file.seek(SeekFrom::Start(offset))?;
                file.write_all(&payload)?;
                bytes_written += payload.len() as u64;
                if !received_files.contains(&out_path) {
                    received_files.push(out_path);
                }
            }
            other => {
                return Err(io::Error::new(io::ErrorKind::InvalidData, format!("unknown command {other}")));
            }
        }
    }

    Ok(TransferReport { expected_files, received_files, bytes_written })
}

/// TCP server listening for incoming mobile/LAN transfers.
pub struct LanReceiver {
    listener: TcpListener,
    dest_dir: PathBuf,
}

impl LanReceiver {
    pub fn bind(addr: &str, dest_dir: PathBuf) -> io::Result<Self> {
        let listener = TcpListener::bind(addr)?;
        Ok(Self { listener, dest_dir })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.listener.local_addr()
    }

    pub fn accept_one(&self) -> io::Result<TransferReport> {
        let (mut stream, _) = self.listener.accept()?;
        receive_stream(&mut stream, &self.dest_dir)
    }

    pub fn connect_send(addr: SocketAddr, files: &[(&str, &[u8])]) -> io::Result<()> {
        let mut stream = TcpStream::connect(addr)?;
        let count = u16::try_from(files.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "too many files"))?;
        write_total_notify(&mut stream, count)?;
        for &(name, data) in files {
            write_file_chunks(&mut stream, name, data, 64 * 1024)?;
        }
        stream.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lan_transfer_roundtrip_and_traversal_rejected() {
        let dir = std::env::temp_dir().join(format!("volpe-lan-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let rx = LanReceiver::bind("127.0.0.1:0", dir.clone()).unwrap();
        let addr = rx.local_addr().unwrap();
        let payload = b"ply\nformat ascii 1.0\nend_header\n".to_vec();
        let handle = std::thread::spawn({
            let p = payload.clone();
            move || LanReceiver::connect_send(addr, &[("scan_01.ply", &p)]).unwrap()
        });
        let report = rx.accept_one().unwrap();
        handle.join().unwrap();
        assert_eq!(report.expected_files, Some(1));
        assert_eq!(report.bytes_written, payload.len() as u64);
        assert_eq!(std::fs::read(dir.join("scan_01.ply")).unwrap(), payload);

        // Path traversal must fail even before file write
        assert!(sanitize_filename("../evil.ply").is_err());
        assert!(sanitize_filename("a/b.ply").is_err());
        assert!(sanitize_filename("").is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
