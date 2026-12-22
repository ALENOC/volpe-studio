//! Loads hand-made device files: valid ones, odd ones and broken ones.

use std::path::Path;
use volpe_oneshot::device::load;

#[test]
fn device_files_are_accepted_or_refused() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/device_files");
    // 0 accepted, 1 pattern refused, 2 unreadable.
    let expected = [
        ("bad_camera_line", 2),
        ("bad_element_line", 2),
        ("bad_header", 2),
        ("cols_215", 0),
        ("cols_217", 0),
        ("comma_sep", 1),
        ("empty_code", 2),
        ("five_patterns", 1),
        ("no_elements", 2),
        ("one_element", 0),
        ("random_bits_4x216", 1),
        ("random_pats_0", 0),
        ("random_pats_1", 0),
        ("random_pats_2", 0),
        ("random_pats_3", 0),
        ("random_pats_4", 0),
        ("random_pats_5", 0),
        ("rows_5", 0),
        ("rows_6", 1),
        ("rows_mixed", 0),
        ("seven_patterns_4x343", 1),
        ("six_patterns_4x343", 0),
        ("truncated_code", 2),
        ("valid_4x216", 0),
        ("valid_4x216_crlf", 0),
        ("valid_4x216_other_pats", 0),
        ("valid_4x216_vals_3_4", 0),
        ("zero_values", 1),
    ];
    for (name, want) in expected {
        let text = std::fs::read_to_string(dir.join(format!("{name}.txt"))).unwrap();
        let got = load(&text);
        assert_eq!(got.rc, want, "{name}: {:?}", got.messages);
        assert_eq!(got.file.is_none(), want == 2, "{name}");
        assert!(want != 1 || !got.messages.is_empty(), "{name} is refused without a reason");
    }
}
