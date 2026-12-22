//! Persisted GUI settings backed by `volpe_core::settings::Settings`.

use std::path::{Path, PathBuf};

pub use volpe_core::settings::Settings;

/// `$XDG_CONFIG_HOME/volpe-studio/settings.conf`, falling back to `~/.config/volpe-studio/settings.conf`.
pub fn path() -> PathBuf {
    config_root().join("volpe-studio").join("settings.conf")
}

/// Legacy configuration path `$XDG_CONFIG_HOME/volpe/gui.conf` migrated on first load.
pub fn legacy_path() -> PathBuf {
    config_root().join("volpe").join("gui.conf")
}

fn config_root() -> PathBuf {
    std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
        .unwrap_or_else(|| {
            let home = std::env::var_os("HOME").map(PathBuf::from).unwrap_or_else(|| PathBuf::from("."));
            home.join(".config")
        })
}

/// Loads settings from `p`; falls back to legacy `gui.conf` when loading the default config path.
pub fn load(p: &Path) -> Settings {
    if p.exists() {
        return Settings::load(p);
    }
    if p == path() {
        let legacy = legacy_path();
        if legacy.exists() {
            return Settings::load(&legacy);
        }
    }
    Settings::default()
}

/// Writes the settings file, creating the parent directory.
pub fn save(p: &Path, s: &Settings) -> Result<(), String> {
    s.save(p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use volpe_core::settings::{Unit, RECENT_CAP};

    #[test]
    fn roundtrip() {
        let dir = std::env::temp_dir().join(format!("volpe-gui-settings-{}", std::process::id()));
        let p = dir.join("settings.conf");
        let mut s = Settings {
            brightness: 3,
            tsdf_resolution: 0.5,
            tsdf_min_weight: 2.0,
            dark_theme: false,
            ..Default::default()
        };
        s.language = "it".to_string();
        s.unit = Unit::Inch;
        s.push_recent_file("/a.ply");
        s.push_recent_project("/proj.volpe");
        save(&p, &s).unwrap();
        let mut loaded = load(&p);
        loaded.revision = s.revision;
        assert_eq!(loaded, s);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn recent_lists_are_capped_deduped_and_ordered() {
        let mut s = Settings::default();
        for i in 0..(RECENT_CAP + 3) {
            s.push_recent_file(&format!("/f{i}.ply"));
        }
        assert_eq!(s.recent_files.len(), RECENT_CAP);
        assert_eq!(s.recent_files[0], format!("/f{}.ply", RECENT_CAP + 2));
        s.push_recent_file("/f0.ply");
        assert_eq!(s.recent_files[0], "/f0.ply");
        assert_eq!(s.recent_files.iter().filter(|p| *p == "/f0.ply").count(), 1);
        s.push_recent_file("");
        assert_eq!(s.recent_files[0], "/f0.ply");
    }

    #[test]
    fn missing_file_gives_defaults() {
        let s = load(Path::new("/nonexistent/volpe-studio/settings.conf"));
        assert_eq!(s, Settings::default());
    }

    #[test]
    fn invalid_values_and_legacy_aliases_handled() {
        let dir = std::env::temp_dir().join(format!("volpe-gui-bad-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("gui.conf");
        std::fs::write(&p, "brightness=99\nvoxel=-1\nmin_weight=abc\ntheme=light\n").unwrap();
        let s = load(&p);
        assert_eq!(s.brightness, Settings::default().brightness);
        assert_eq!(s.tsdf_resolution, 1.0);
        assert!(!s.dark_theme);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
