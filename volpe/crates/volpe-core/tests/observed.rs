//! Acceptance tests for the device tables, serial-number rules, brightness levels,
//! Sonix flash protocol and calibration parser.

use volpe_core::brightness::{
    dshow_exposure_to_v4l2_100us, level, BrightLevel, DEFAULT_LEVEL, INITIAL_LEVEL, KYT_BACKLIGHT,
};
use volpe_core::calib::{parse_calib, CameraParam};
use volpe_core::device::{device_type_from_sn, DeviceType};
use volpe_core::sonix::{
    flash_read_chunks, flash_read_payload, flash_read_request, parse_sn, FLASH_CTRL_SELECTOR,
    FOX_CAMERA_A_PID, FOX_CAMERA_B_PID, SN_FLASH_ADDR, SN_LEN, SONIX_SYS_XU_GUID, SONIX_VID,
    XU_FLASH_LEN,
};

#[test]
fn device_type_numbers() {
    assert_eq!(DeviceType::Fox.as_u8(), 22);
    assert_eq!(DeviceType::MooseLite.as_u8(), 14);
    assert_eq!(DeviceType::Moose.as_u8(), 13);
    assert_eq!(DeviceType::Unknown.as_u8(), 0);
    assert_eq!(DeviceType::from_u8(22), Some(DeviceType::Fox));
    assert_eq!(DeviceType::from_u8(14), Some(DeviceType::MooseLite));
    assert_eq!(DeviceType::from_u8(4), None);
    assert_eq!(DeviceType::from_u8(23), None);
    for v in [0u8, 1, 2, 3, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22] {
        assert_eq!(DeviceType::from_u8(v).map(|t| t.as_u8()), Some(v), "round trip {v}");
    }
}

#[test]
fn device_names() {
    assert_eq!(DeviceType::Fox.name(), Some("Fox"));
    assert_eq!(DeviceType::MooseLite.name(), Some("Moose Lite"));
    assert_eq!(DeviceType::Moose.name(), Some("Moose"));
    assert_eq!(DeviceType::Mole2.name(), Some("Mole2"));
    assert_eq!(DeviceType::ScanMaster2.name(), Some("ScanMaster2"));
    assert_eq!(DeviceType::Jmc1M.name(), Some("JMC1_M"));
    assert_eq!(DeviceType::Seal.name(), Some("Seal"));
    assert_eq!(DeviceType::SealLite.name(), Some("Seal Lite"));
    assert_eq!(DeviceType::Unknown.name(), None);
}

#[test]
fn serial_number_rules() {
    assert_eq!(device_type_from_sn("JMM8000123"), DeviceType::Fox);
    assert_eq!(device_type_from_sn("JMM4ABCDEF"), DeviceType::MooseLite);
    assert_eq!(device_type_from_sn("JMM3ABCDEF"), DeviceType::Moose);
    assert_eq!(device_type_from_sn("JMM2ABCDEF"), DeviceType::Mole2);
    assert_eq!(device_type_from_sn("JMM1ABCDEF"), DeviceType::Mole);
    assert_eq!(device_type_from_sn("JMM5ABCDEF"), DeviceType::ScanMaster2);
    assert_eq!(device_type_from_sn("JMSWABCDEF"), DeviceType::Whale);
    assert_eq!(device_type_from_sn("JML1ABCDEF"), DeviceType::Lynx);
    assert_eq!(device_type_from_sn("JMS2ABCDEF"), DeviceType::Seal);
    assert_eq!(device_type_from_sn("JMS1ABCDEF"), DeviceType::SealLite);
    assert_eq!(device_type_from_sn("JME1ABCDEF"), DeviceType::Jme1);
    assert_eq!(device_type_from_sn("JMA1ABCDEF"), DeviceType::Jma1);
    assert_eq!(device_type_from_sn("JMC1S12345"), DeviceType::Jmc1S);
    assert_eq!(device_type_from_sn("JMC1M12345"), DeviceType::Jmc1M);
    assert_eq!(device_type_from_sn("JMC1L12345"), DeviceType::Jmc1L);
    assert_eq!(device_type_from_sn("CRS1ABCDEF"), DeviceType::CrScan01);
    assert_eq!(device_type_from_sn("CRSLABCDEFG"), DeviceType::CrScanLizard);
    assert_eq!(device_type_from_sn("ABCDE"), DeviceType::MagicSwift);
    assert_eq!(device_type_from_sn("ABCDEF"), DeviceType::MagicSwift);
    // length rules
    assert_eq!(device_type_from_sn("JMM800012"), DeviceType::Unknown);
    assert_eq!(device_type_from_sn("JMM80001234"), DeviceType::Unknown);
    assert_eq!(device_type_from_sn("CRSLABCDEF"), DeviceType::Unknown);
    assert_eq!(device_type_from_sn("CRS1ABCDEFG"), DeviceType::Unknown);
    // prefixes are case sensitive
    assert_eq!(device_type_from_sn("jmm8000123"), DeviceType::Unknown);
    assert_eq!(device_type_from_sn(""), DeviceType::Unknown);
    assert_eq!(device_type_from_sn("XXXX000123"), DeviceType::Unknown);
}

#[test]
fn distance_levels() {
    let fox = [400, 370, 340, 310, 280, 250];
    assert_eq!(DeviceType::Fox.distance_levels_mm(), Some(fox));
    assert_eq!(DeviceType::MooseLite.distance_levels_mm(), Some(fox));
    assert_eq!(DeviceType::Jmc1M.distance_levels_mm(), Some(fox));
    assert_eq!(DeviceType::Unknown.distance_levels_mm(), None);
}

#[test]
fn brightness_table() {
    let expected: [(u8, i32, u32); 9] = [
        (1, -9, 20),
        (2, -9, 40),
        (3, -8, 10),
        (4, -8, 20),
        (5, -7, 0),
        (6, -7, 20),
        (7, -7, 50),
        (8, -6, 30),
        (9, -6, 60),
    ];
    for (lvl, exp, gain) in expected {
        assert_eq!(
            level(lvl),
            Some(BrightLevel { exposure_log2: exp, gain }),
            "level {lvl}"
        );
    }
    assert_eq!(level(0), None);
    assert_eq!(level(10), None);
    assert_eq!(DEFAULT_LEVEL, 6);
    assert_eq!(INITIAL_LEVEL, 4);
    assert_eq!(KYT_BACKLIGHT, 10);
}

#[test]
fn exposure_conversion() {
    assert_eq!(dshow_exposure_to_v4l2_100us(-9), 20);
    assert_eq!(dshow_exposure_to_v4l2_100us(-8), 39);
    assert_eq!(dshow_exposure_to_v4l2_100us(-7), 78);
    assert_eq!(dshow_exposure_to_v4l2_100us(-6), 156);
    assert_eq!(dshow_exposure_to_v4l2_100us(0), 10000);
    assert_eq!(dshow_exposure_to_v4l2_100us(-13), 1);
    assert_eq!(dshow_exposure_to_v4l2_100us(-20), 1);
}

#[test]
fn sonix_constants() {
    assert_eq!(
        SONIX_SYS_XU_GUID,
        [
            0x70, 0x33, 0xf0, 0x28, 0x11, 0x63, 0x2e, 0x4a, 0xba, 0x2c, 0x68, 0x90, 0xeb, 0x33,
            0x40, 0x16
        ]
    );
    assert_eq!(FLASH_CTRL_SELECTOR, 3);
    assert_eq!(XU_FLASH_LEN, 11);
    assert_eq!(SN_FLASH_ADDR, 0x1F100);
    assert_eq!(SN_LEN, 10);
    assert_eq!(SONIX_VID, 0x0c45);
    assert_eq!(FOX_CAMERA_A_PID, 0x636a);
    assert_eq!(FOX_CAMERA_B_PID, 0x636b);
}

#[test]
fn sonix_flash_request() {
    assert_eq!(flash_read_request(0x1F100, 8), [0x00, 0xF1, 0x98, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(flash_read_request(0x1F108, 2), [0x08, 0xF1, 0x92, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(flash_read_request(0x0123, 4), [0x23, 0x01, 0x84, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(flash_read_request(0xFFFF, 1), [0xFF, 0xFF, 0x81, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(flash_read_request(0x2ABCD, 1), [0xCD, 0xAB, 0xA1, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(flash_read_request(0x30000, 8), [0x00, 0x00, 0xB8, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(flash_read_request(0x4F0F0, 3), [0xF0, 0xF0, 0xB3, 0, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
#[should_panic]
fn sonix_flash_request_rejects_zero_len() {
    let _ = flash_read_request(0x1F100, 0);
}

#[test]
#[should_panic]
fn sonix_flash_request_rejects_long_len() {
    let _ = flash_read_request(0x1F100, 9);
}

#[test]
fn sonix_chunks_and_payload() {
    assert_eq!(flash_read_chunks(0x1F100, 10), vec![(0x1F100, 8), (0x1F108, 2)]);
    assert_eq!(flash_read_chunks(0x1F100, 16), vec![(0x1F100, 8), (0x1F108, 8)]);
    assert_eq!(flash_read_chunks(0x100, 3), vec![(0x100, 3)]);
    assert_eq!(flash_read_chunks(0x100, 0), vec![]);
    let resp = [0xAA, 0xBB, 0xCC, b'J', b'M', b'M', b'8', b'0', b'0', b'0', b'1'];
    assert_eq!(flash_read_payload(&resp, 8), b"JMM80001");
    assert_eq!(flash_read_payload(&resp, 2), b"JM");
}

#[test]
fn sonix_serial_number() {
    assert_eq!(parse_sn(b"JMM8000123"), Some("JMM8000123".to_string()));
    assert_eq!(parse_sn(&[0xFF; 10]), None);
    assert_eq!(parse_sn(b"JMM8000\0\0\0"), Some("JMM8000".to_string()));
    assert_eq!(parse_sn(&[0u8; 10]), None);
}

const SAMPLE_CALIB: &str = "\
*****DevID:JMM8000123***CalibrateDate:2026-03-01***Type:22*****
1000.5 1001.25 640.0 360.5 0.1 -0.2 0.001 0.002 0.05 0.01 0.02 0.03 -50.0 0.5 1.5
900.0 901.0 630.0 350.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0

not numbers here
1 2 3
";

#[test]
fn calib_parse_sample() {
    let c = parse_calib(SAMPLE_CALIB).expect("parse");
    assert_eq!(c.dev_id.as_deref(), Some("JMM8000123"));
    assert_eq!(c.calibrate_date.as_deref(), Some("2026-03-01"));
    assert_eq!(c.calib_type.as_deref(), Some("22"));
    assert_eq!(c.cameras.len(), 2);
    let a: &CameraParam = &c.cameras[0];
    assert_eq!(a.fx, 1000.5);
    assert_eq!(a.fy, 1001.25);
    assert_eq!(a.cx, 640.0);
    assert_eq!(a.cy, 360.5);
    assert_eq!(a.dist, [0.1f32, -0.2, 0.001, 0.002, 0.05]);
    assert_eq!(a.rotation, [0.01, 0.02, 0.03]);
    assert_eq!(a.translation, [-50.0, 0.5, 1.5]);
    assert_eq!(c.cameras[1].fx, 900.0);
}

#[test]
fn calib_parse_whitespace_and_crlf() {
    let text = "*DevID: JMM4ABCDEF ***Type: 14\r\n  1  2   3 4 5 6 7 8 9 10 11 12 13 14 15  \r\n";
    let c = parse_calib(text).expect("parse");
    assert_eq!(c.dev_id.as_deref(), Some("JMM4ABCDEF"));
    assert_eq!(c.calib_type.as_deref(), Some("14"));
    assert_eq!(c.calibrate_date, None);
    assert_eq!(c.cameras.len(), 1);
    assert_eq!(c.cameras[0].translation, [13.0, 14.0, 15.0]);
}

#[test]
fn calib_parse_no_camera_is_error() {
    assert!(parse_calib("*DevID:X\nfoo\n").is_err());
    assert!(parse_calib("").is_err());
}
