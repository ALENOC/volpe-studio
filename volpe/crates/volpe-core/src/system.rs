//! Application logging, host system information and a single-instance guard.
//!
//! Hand-rolled on the standard library: a leveled logger that writes to stderr
//! and an optional file, a snapshot of host facts, and a PID lock file that
//! detects (and reclaims stale) other instances. No external dependencies.

use std::path::{Path, PathBuf};

/// Log severity, ordered from most to least severe.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Error,
    Warn,
    Info,
    Debug,
}

impl Level {
    /// Uppercase token used in log lines.
    pub fn token(self) -> &'static str {
        match self {
            Level::Error => "ERROR",
            Level::Warn => "WARN",
            Level::Info => "INFO",
            Level::Debug => "DEBUG",
        }
    }
}

/// Seconds since the UNIX epoch, or 0 if the clock is before it.
fn epoch_secs() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

/// Leveled logger writing to stderr and, optionally, appending to a file.
#[derive(Debug, Clone)]
pub struct Logger {
    pub min_level: Level,
    pub file: Option<PathBuf>,
}

impl Logger {
    /// A logger that emits messages at `min_level` or more severe.
    pub fn new(min_level: Level) -> Logger {
        Logger { min_level, file: None }
    }

    /// Also appends emitted lines to `path`.
    pub fn with_file(mut self, path: impl Into<PathBuf>) -> Logger {
        self.file = Some(path.into());
        self
    }

    /// Emits one line if `level` passes the threshold. Returns whether it logged.
    pub fn log(&self, level: Level, msg: &str) -> bool {
        if level > self.min_level {
            return false;
        }
        let line = format!("[{} {}] {}\n", epoch_secs(), level.token(), msg);
        eprint!("{line}");
        if let Some(p) = &self.file {
            if let Some(dir) = p.parent() {
                let _ = std::fs::create_dir_all(dir);
            }
            use std::io::Write;
            if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(p) {
                let _ = f.write_all(line.as_bytes());
            }
        }
        true
    }

    /// Logs at `Error`.
    pub fn error(&self, msg: &str) -> bool {
        self.log(Level::Error, msg)
    }

    /// Logs at `Warn`.
    pub fn warn(&self, msg: &str) -> bool {
        self.log(Level::Warn, msg)
    }

    /// Logs at `Info`.
    pub fn info(&self, msg: &str) -> bool {
        self.log(Level::Info, msg)
    }

    /// Logs at `Debug`.
    pub fn debug(&self, msg: &str) -> bool {
        self.log(Level::Debug, msg)
    }
}

/// A snapshot of host facts useful for diagnostics and the About panel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SystemInfo {
    pub os: String,
    pub arch: String,
    pub cpu_count: usize,
    pub cpu_model: String,
    pub hostname: String,
}

impl SystemInfo {
    /// Gathers host facts from the standard library and the platform.
    pub fn gather() -> SystemInfo {
        SystemInfo {
            os: std::env::consts::OS.to_string(),
            arch: std::env::consts::ARCH.to_string(),
            cpu_count: std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1),
            cpu_model: cpu_model(),
            hostname: hostname(),
        }
    }
}

fn cpu_model() -> String {
    if let Ok(text) = std::fs::read_to_string("/proc/cpuinfo") {
        for line in text.lines() {
            if let Some((k, v)) = line.split_once(':') {
                if k.trim() == "model name" {
                    return v.trim().to_string();
                }
            }
        }
    }
    "unknown".to_string()
}

fn hostname() -> String {
    if let Ok(h) = std::fs::read_to_string("/etc/hostname") {
        let h = h.trim();
        if !h.is_empty() {
            return h.to_string();
        }
    }
    for key in ["HOSTNAME", "COMPUTERNAME"] {
        if let Ok(h) = std::env::var(key) {
            if !h.is_empty() {
                return h;
            }
        }
    }
    "unknown".to_string()
}

/// Whether a process with `pid` is currently alive (best effort).
fn process_alive(pid: u32) -> bool {
    #[cfg(target_os = "linux")]
    {
        let proc_dir = Path::new("/proc").join(pid.to_string());
        if !proc_dir.exists() {
            return false;
        }
        if let Ok(stat) = std::fs::read_to_string(proc_dir.join("stat")) {
            if let Some(after_comm) = stat.rsplit_once(')') {
                if after_comm.1.trim_start().starts_with('Z') {
                    return false;
                }
            }
        }
        true
    }
    #[cfg(not(target_os = "linux"))]
    {
        // Without a portable liveness probe, assume an existing lock is live.
        let _ = pid;
        true
    }
}

/// Single-instance guard backed by a PID lock file. Removed on drop.
#[derive(Debug)]
pub struct RunGuard {
    path: PathBuf,
    acquired: bool,
}

impl RunGuard {
    /// Tries to become the running instance. Fails if a live instance holds the
    /// lock; a stale lock (dead PID) is reclaimed.
    pub fn acquire(path: impl Into<PathBuf>) -> Result<RunGuard, String> {
        let path = path.into();
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        for _ in 0..2 {
            match std::fs::OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(mut f) => {
                    use std::io::Write;
                    let _ = writeln!(f, "{}", std::process::id());
                    return Ok(RunGuard { path, acquired: true });
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                    let pid = std::fs::read_to_string(&path)
                        .ok()
                        .and_then(|t| t.trim().parse::<u32>().ok());
                    match pid {
                        Some(p) if process_alive(p) => {
                            return Err(format!("another instance is running (pid {p})"));
                        }
                        _ => {
                            // stale or unreadable lock: remove and retry once
                            let _ = std::fs::remove_file(&path);
                        }
                    }
                }
                Err(e) => return Err(e.to_string()),
            }
        }
        Err("could not acquire instance lock".to_string())
    }
}

impl Drop for RunGuard {
    fn drop(&mut self) {
        if self.acquired {
            let own = std::process::id();
            let owner = std::fs::read_to_string(&self.path)
                .ok()
                .and_then(|t| t.trim().parse::<u32>().ok());
            if owner == Some(own) {
                let _ = std::fs::remove_file(&self.path);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(tag: &str) -> PathBuf {
        std::env::temp_dir().join(format!("volpe-core-system-{tag}-{}", std::process::id()))
    }

    #[test]
    fn logger_filters_and_writes_file() {
        let dir = tmp("log");
        let p = dir.join("app.log");
        let log = Logger::new(Level::Info).with_file(&p);
        assert!(log.error("boom"));
        assert!(log.info("hello"));
        assert!(!log.debug("hidden"));
        let text = std::fs::read_to_string(&p).unwrap();
        assert!(text.contains("ERROR] boom"));
        assert!(text.contains("INFO] hello"));
        assert!(!text.contains("hidden"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn system_info_is_populated() {
        let info = SystemInfo::gather();
        assert!(!info.os.is_empty());
        assert!(!info.arch.is_empty());
        assert!(info.cpu_count >= 1);
        assert!(!info.hostname.is_empty());
    }

    #[test]
    fn run_guard_blocks_second_instance() {
        let dir = tmp("guard");
        let p = dir.join("app.lock");
        let first = RunGuard::acquire(&p).unwrap();
        assert!(p.exists());
        assert!(RunGuard::acquire(&p).is_err());
        drop(first);
        assert!(!p.exists());
        let second = RunGuard::acquire(&p).unwrap();
        drop(second);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn run_guard_reclaims_stale_lock() {
        let dir = tmp("stale");
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("app.lock");
        // a PID that cannot be alive
        std::fs::write(&p, "4294967295\n").unwrap();
        let guard = RunGuard::acquire(&p).unwrap();
        let text = std::fs::read_to_string(&p).unwrap();
        assert_eq!(text.trim().parse::<u32>().unwrap(), std::process::id());
        drop(guard);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
