//! UI string catalog for Volpe Studio: English and Italian.
//!
//! Hand-rolled lookup over a static table; no gettext or external deps. Unknown
//! languages fall back to English and unknown keys render empty so a missing
//! translation never panics. The shell strings (tabs, toolbar, data list,
//! settings, measurement) are covered; specialized panels fall back to English.

/// A supported UI language.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lang {
    En,
    It,
}

impl Lang {
    /// Parses a language token; anything but Italian gives English.
    pub fn parse(s: &str) -> Lang {
        match s.trim().to_ascii_lowercase().as_str() {
            "it" | "italian" | "italiano" => Lang::It,
            _ => Lang::En,
        }
    }

    /// Short persistence token.
    pub fn token(self) -> &'static str {
        match self {
            Lang::En => "en",
            Lang::It => "it",
        }
    }

    /// Human-readable name shown in the language picker.
    pub fn label(self) -> &'static str {
        match self {
            Lang::En => "English",
            Lang::It => "Italiano",
        }
    }
}

/// `(key, english, italian)` rows. Keys are stable identifiers used by the GUI.
const CATALOG: &[(&str, &str, &str)] = &[
    ("tab.scan", "Scan", "Scansione"),
    ("tab.process", "Work Panel", "Pannello di lavoro"),
    ("tab.align", "Alignment", "Allineamento"),
    ("tab.measure", "Measurement", "Misurazione"),
    ("tab.calibrate", "Calibration", "Calibrazione"),
    ("tab.export", "Export", "Esporta"),
    ("tab.settings", "Settings", "Impostazioni"),
    ("toolbar.project", "Project", "Progetto"),
    ("toolbar.home", "Home", "Home"),
    ("toolbar.export", "Export", "Esporta"),
    ("toolbar.save", "Save", "Salva"),
    ("toolbar.open", "Open", "Apri"),
    ("toolbar.new", "New", "Nuovo"),
    ("data.title", "Data", "Dati"),
    ("data.open_mesh", "Open mesh", "Apri mesh"),
    ("data.load", "Load", "Carica"),
    ("data.fit", "Fit", "Adatta"),
    ("data.show_scene", "Show scene", "Mostra scena"),
    ("data.no_scene", "No scene loaded.", "Nessuna scena caricata."),
    ("data.clear", "Clear scene", "Pulisci scena"),
    ("data.project_file", "Project file", "File progetto"),
    ("data.save_project", "Save project", "Salva progetto"),
    ("data.open_project", "Open project", "Apri progetto"),
    ("settings.title", "Settings", "Impostazioni"),
    ("settings.brightness", "Default brightness", "Luminosita predefinita"),
    ("settings.voxel", "Default voxel (mm)", "Voxel predefinito (mm)"),
    ("settings.min_weight", "Default min weight", "Peso minimo predefinito"),
    ("settings.dark", "Dark theme", "Tema scuro"),
    ("settings.language", "Language", "Lingua"),
    ("settings.unit", "Measurement unit", "Unita di misura"),
    ("settings.save", "Save", "Salva"),
    ("settings.recent_files", "Recent files", "File recenti"),
    ("settings.recent_projects", "Recent projects", "Progetti recenti"),
    ("settings.none", "None", "Nessuno"),
    ("measure.click_two", "Click two surface points.", "Fai clic su due punti della superficie."),
    ("measure.clear", "Clear", "Pulisci"),
    ("toolbar.help", "Help", "Aiuto"),
    ("toolbar.undo", "Undo", "Annulla"),
    ("toolbar.redo", "Redo", "Ripeti"),
    ("data.browse", "Browse", "Sfoglia"),
    ("data.duplicate", "Duplicate", "Duplica"),
    ("data.rename", "Rename", "Rinomina"),
    ("settings.tab.scan", "Scan", "Scansione"),
    ("settings.tab.rebuild", "Rebuild", "Ricostruzione"),
    ("settings.tab.display", "Display", "Visualizzazione"),
    ("settings.tab.system", "System", "Sistema"),
    ("scan.countdown", "Countdown (s)", "Conto alla rovescia (s)"),
    ("scan.turntable", "Turntable and Accessories", "Piatto rotante e accessori"),
    ("process.wizard", "Processing Pipeline", "Pipeline di elaborazione"),
    ("process.transform", "Transform & Orient", "Trasforma e orienta"),
    ("export.lan_title", "LAN Transfer Receiver", "Ricezione trasferimento LAN"),
    ("calib.store_title", "Local Calibration Store", "Archivio calibrazioni locale"),
    ("help.title", "Volpe Studio Guide & Shortcuts", "Guida e scorciatoie di Volpe Studio"),
];

/// Looks up `key` in `lang`. Returns the empty string for an unknown key.
pub fn tr(lang: Lang, key: &str) -> &'static str {
    for (k, en, it) in CATALOG {
        if *k == key {
            return match lang {
                Lang::It => it,
                Lang::En => en,
            };
        }
    }
    ""
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_defaults_to_english() {
        assert_eq!(Lang::parse("en"), Lang::En);
        assert_eq!(Lang::parse("it"), Lang::It);
        assert_eq!(Lang::parse("Italiano"), Lang::It);
        assert_eq!(Lang::parse("zz"), Lang::En);
        assert_eq!(Lang::parse(""), Lang::En);
    }

    #[test]
    fn token_roundtrips() {
        for l in [Lang::En, Lang::It] {
            assert_eq!(Lang::parse(l.token()), l);
        }
    }

    #[test]
    fn catalog_is_complete_and_unique() {
        let mut keys: Vec<&str> = CATALOG.iter().map(|r| r.0).collect();
        keys.sort_unstable();
        let n = keys.len();
        keys.dedup();
        assert_eq!(keys.len(), n, "duplicate catalog key");
        for (k, en, it) in CATALOG {
            assert!(!k.is_empty() && !en.is_empty() && !it.is_empty(), "{k} has empty text");
        }
    }

    #[test]
    fn tr_returns_language_text() {
        assert_eq!(tr(Lang::En, "tab.scan"), "Scan");
        assert_eq!(tr(Lang::It, "tab.scan"), "Scansione");
        assert_eq!(tr(Lang::It, "settings.language"), "Lingua");
    }

    #[test]
    fn tr_unknown_key_is_empty() {
        assert_eq!(tr(Lang::En, "no.such.key"), "");
        assert_eq!(tr(Lang::It, "no.such.key"), "");
    }
}
