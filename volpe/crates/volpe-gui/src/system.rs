//! Small host queries for the status bar: local clock and memory use.

use std::ffi::{c_char, c_int, c_long};

/// Broken-down time as laid out by the Linux C library.
#[repr(C)]
struct Tm {
    sec: c_int,
    min: c_int,
    hour: c_int,
    mday: c_int,
    mon: c_int,
    year: c_int,
    wday: c_int,
    yday: c_int,
    isdst: c_int,
    gmtoff: c_long,
    zone: *const c_char,
}

unsafe extern "C" {
    fn localtime_r(time: *const i64, out: *mut Tm) -> *mut Tm;
}

/// Local wall clock as `HH:MM:SS`.
pub fn clock() -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs() as i64);
    let mut tm = std::mem::MaybeUninit::<Tm>::zeroed();
    // SAFETY: both pointers are valid for the call and `Tm` matches the 64-bit Linux ABI.
    let tm = unsafe {
        if localtime_r(&now, tm.as_mut_ptr()).is_null() {
            return String::new();
        }
        tm.assume_init()
    };
    format!("{:02}:{:02}:{:02}", tm.hour, tm.min, tm.sec)
}

/// System memory in use (percent) and resident memory of this process (MB).
pub fn memory() -> Option<(u32, u64)> {
    let info = std::fs::read_to_string("/proc/meminfo").ok()?;
    let own = std::fs::read_to_string("/proc/self/status").ok()?;
    let kb = |text: &str, key: &str| -> Option<u64> {
        text.lines().find_map(|l| l.strip_prefix(key))?.split_whitespace().next()?.parse().ok()
    };
    let total = kb(&info, "MemTotal:")?.max(1);
    let free = kb(&info, "MemAvailable:")?;
    Some(((total.saturating_sub(free) * 100 / total) as u32, kb(&own, "VmRSS:")? / 1024))
}

#[cfg(test)]
mod tests {
    #[test]
    fn host_queries_answer() {
        let c = super::clock();
        assert_eq!((c.len(), &c[2..3], &c[5..6]), (8, ":", ":"));
        let (used, own) = super::memory().unwrap();
        assert!(used <= 100 && own > 0);
    }
}
