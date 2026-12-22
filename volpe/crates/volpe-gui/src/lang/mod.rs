//! Interface languages beyond the English and Italian text kept in the code.
//!
//! Each table is keyed by the English wording. A text without an entry is
//! shown in English, so a missing translation never hides a control.

mod de;
mod es;
mod fr;
mod it;
mod pt;
mod zh;

use std::borrow::Cow;
use std::collections::HashMap;
use std::fmt::Display;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;

/// Language codes with the names shown in the settings.
pub const LANGUAGES: [(&str, &str); 7] = [
    ("en", "English"),
    ("it", "Italiano"),
    ("de", "Deutsch"),
    ("fr", "Fran\u{e7}ais"),
    ("es", "Espa\u{f1}ol"),
    ("pt", "Portugu\u{ea}s"),
    ("zh", "Chinese (simplified)"),
];

type Table = HashMap<&'static str, &'static str>;

/// Position in `LANGUAGES` of the language in use, for text built away from the
/// interface state.
static CURRENT: AtomicUsize = AtomicUsize::new(0);

/// Chooses the language of `tr`, `say` and `any`.
pub fn set(language: &str) {
    CURRENT.store(LANGUAGES.iter().position(|l| l.0 == language).unwrap_or(0), Ordering::Relaxed);
}

/// Text for `language`, or `None` when it has no entry.
pub fn find(language: &str, english: &str) -> Option<&'static str> {
    static TABLES: [OnceLock<Table>; 6] = [const { OnceLock::new() }; 6];
    let (slot, rows) = match language {
        "it" => (0, it::TEXT),
        "de" => (1, de::TEXT),
        "fr" => (2, fr::TEXT),
        "es" => (3, es::TEXT),
        "pt" => (4, pt::TEXT),
        "zh" => (5, zh::TEXT),
        _ => return None,
    };
    TABLES[slot].get_or_init(|| rows.iter().copied().collect()).get(english).copied()
}

fn current(english: &str) -> Option<&'static str> {
    find(LANGUAGES[CURRENT.load(Ordering::Relaxed)].0, english)
}

/// Translates a fixed text.
pub fn tr(english: &'static str) -> &'static str {
    current(english).unwrap_or(english)
}

/// Translates a text and puts the values in place of each `{}`, in order.
pub fn say(english: &'static str, values: &[&dyn Display]) -> String {
    fill(tr(english), values)
}

fn fill(template: &str, values: &[&dyn Display]) -> String {
    let mut parts = template.split("{}");
    let mut out = parts.next().unwrap_or_default().to_owned();
    for (part, value) in parts.zip(values) {
        out.push_str(&value.to_string());
        out.push_str(part);
    }
    out
}

/// Translates a message made elsewhere, also when a name or path precedes it.
pub fn any(text: &str) -> Cow<'_, str> {
    if let Some(found) = current(text) {
        return found.into();
    }
    let known = text.match_indices(": ").find_map(|(at, _)| Some((at + 2, current(&text[at + 2..])?)));
    match known {
        Some((at, found)) => format!("{}{found}", &text[..at]).into(),
        None => text.into(),
    }
}

/// System font with Chinese glyphs and the face to use, if one is installed.
pub fn chinese_font() -> Option<(&'static str, u32)> {
    [
        ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 2),
        ("/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc", 2),
        ("/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc", 2),
        ("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc", 0),
        ("/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc", 0),
        ("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf", 0),
    ]
    .into_iter()
    .find(|(path, _)| std::path::Path::new(path).is_file())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_hold_the_same_keys_once() {
        let keys: Vec<_> = de::TEXT.iter().map(|row| row.0).collect();
        for table in [fr::TEXT, es::TEXT, pt::TEXT, zh::TEXT] {
            assert!(table.iter().map(|row| row.0).eq(keys.iter().copied()));
        }
        let unique: std::collections::HashSet<_> = keys.iter().collect();
        assert_eq!(unique.len(), keys.len());
    }

    #[test]
    fn placeholders_and_shortcuts_survive_translation() {
        for table in [it::TEXT, de::TEXT, fr::TEXT, es::TEXT, pt::TEXT, zh::TEXT] {
            for (english, text) in table {
                assert_eq!(english.matches("{}").count(), text.matches("{}").count(), "{english}");
                assert!(!text.trim().is_empty(), "{english}");
                assert_eq!(english.ends_with("..."), text.ends_with("..."), "{english}");
            }
        }
    }

    #[test]
    fn unknown_text_has_no_entry() {
        assert_eq!(find("de", "Save"), Some("Speichern"));
        assert_eq!(find("de", "no such text"), None);
        assert_eq!(find("en", "Save"), None);
    }

    #[test]
    fn values_and_prefixes_stay_in_place() {
        assert_eq!(fill("{} of {} files", &[&2, &"3"]), "2 of 3 files");
        assert_eq!(say("{} pairs saved", &[&4]), "4 pairs saved");
        assert_eq!(any("/a: b/x.ply: unknown"), "/a: b/x.ply: unknown");
    }

    /// Text literals passed as the first argument of `call` in the sources.
    fn used(source: &str, call: &str) -> Vec<String> {
        source.match_indices(call).filter(|(at, _)| !source[..*at].ends_with(|c: char| c.is_alphanumeric() || c == '_'))
            .filter_map(|(at, _)| {
                let rest = source[at + call.len()..].trim_start().strip_prefix('"')?;
                let end = rest.char_indices().find(|&(i, c)| c == '"' && !rest[..i].ends_with('\\'))?.0;
                Some(rest[..end].replace("\\\"", "\""))
            }).collect()
    }

    #[test]
    fn every_interface_text_is_translated() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let mut missing = Vec::new();
        for folder in [root.clone(), root.join("panels")] {
            for file in std::fs::read_dir(folder).unwrap().flatten().filter(|f| f.path().extension().is_some_and(|e| e == "rs")) {
                let source = std::fs::read_to_string(file.path()).unwrap();
                let source = source.split("#[cfg(test)]").next().unwrap();
                for (call, tables) in [("s.t(", 1), ("tr(", 0), ("say(", 0)] {
                    for text in used(source, call) {
                        // Italian for `s.t` is written beside the English text.
                        let lost = LANGUAGES[1 + tables..].iter().filter(|l| find(l.0, &text).is_none()).count();
                        if lost > 0 {
                            missing.push(text);
                        }
                    }
                }
            }
        }
        assert!(missing.is_empty(), "no translation for {missing:#?}");
    }
}
