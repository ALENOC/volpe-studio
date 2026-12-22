//! Scanner models, serial-number rules and per-model tables.
//!
//! Models are identified by the serial-number prefix; the numeric identifiers and the
//! distance levels are hardware facts of the device family.

/// Scanner model and its numeric identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DeviceType {
    /// No known model.
    Unknown = 0,
    /// CR-SCAN 01 (serial prefix CRS1).
    CrScan01 = 1,
    /// CR-Scan Lizard (serial prefix CRSL).
    CrScanLizard = 2,
    /// MagicSwift (5 or 6 character serial).
    MagicSwift = 3,
    /// Whale (JMSW).
    Whale = 6,
    /// Mole (JMM1).
    Mole = 7,
    /// Lynx (JML1).
    Lynx = 8,
    /// Seal (JMS2).
    Seal = 9,
    /// Seal Lite (JMS1).
    SealLite = 10,
    /// Model with serial prefix JMSM.
    Jmsm = 11,
    /// Model with serial prefix JMSC.
    Jmsc = 12,
    /// Moose (JMM3).
    Moose = 13,
    /// Moose Lite (JMM4).
    MooseLite = 14,
    /// Mole2 (JMM2).
    Mole2 = 15,
    /// JME1.
    Jme1 = 16,
    /// JMA1.
    Jma1 = 17,
    /// ScanMaster2 (JMM5).
    ScanMaster2 = 18,
    /// JMC1_S (JMC1S).
    Jmc1S = 19,
    /// JMC1_M (JMC1M).
    Jmc1M = 20,
    /// JMC1_L (JMC1L).
    Jmc1L = 21,
    /// Fox (JMM8).
    Fox = 22,
}

const ALL: [DeviceType; 21] = [
    DeviceType::Unknown,
    DeviceType::CrScan01,
    DeviceType::CrScanLizard,
    DeviceType::MagicSwift,
    DeviceType::Whale,
    DeviceType::Mole,
    DeviceType::Lynx,
    DeviceType::Seal,
    DeviceType::SealLite,
    DeviceType::Jmsm,
    DeviceType::Jmsc,
    DeviceType::Moose,
    DeviceType::MooseLite,
    DeviceType::Mole2,
    DeviceType::Jme1,
    DeviceType::Jma1,
    DeviceType::ScanMaster2,
    DeviceType::Jmc1S,
    DeviceType::Jmc1M,
    DeviceType::Jmc1L,
    DeviceType::Fox,
];

/// Prefix table for 10-character serial numbers, checked in this order.
const SN_PREFIXES: [(&str, DeviceType); 17] = [
    ("JMSC", DeviceType::Jmsc),
    ("JMSM", DeviceType::Jmsm),
    ("JMSW", DeviceType::Whale),
    ("JMM1", DeviceType::Mole),
    ("JMM2", DeviceType::Mole2),
    ("JML1", DeviceType::Lynx),
    ("JMS2", DeviceType::Seal),
    ("JMS1", DeviceType::SealLite),
    ("JMM3", DeviceType::Moose),
    ("JMM4", DeviceType::MooseLite),
    ("JME1", DeviceType::Jme1),
    ("JMA1", DeviceType::Jma1),
    ("JMC1S", DeviceType::Jmc1S),
    ("JMC1M", DeviceType::Jmc1M),
    ("JMC1L", DeviceType::Jmc1L),
    ("JMM5", DeviceType::ScanMaster2),
    ("JMM8", DeviceType::Fox),
];

/// Distance indicator levels in millimetres (far to near) shared by Moose Lite, JMC1_M and Fox.
const LEVELS_400_250: [u32; 6] = [400, 370, 340, 310, 280, 250];

impl DeviceType {
    /// Numeric model identifier.
    pub fn as_u8(self) -> u8 {
        self as u8
    }

    /// Model for a numeric value, `None` if the value is not a known model.
    pub fn from_u8(v: u8) -> Option<DeviceType> {
        ALL.iter().copied().find(|t| t.as_u8() == v)
    }

    /// Display name of the model, `None` when no display name is registered.
    pub fn name(self) -> Option<&'static str> {
        use DeviceType::*;
        Some(match self {
            CrScan01 => "CR-SCAN 01",
            CrScanLizard => "CR-Scan Lizard",
            MagicSwift => "MagicSwift",
            Whale => "Whale",
            Mole => "Mole",
            Lynx => "Lynx",
            Seal => "Seal",
            SealLite => "Seal Lite",
            Moose => "Moose",
            MooseLite => "Moose Lite",
            Mole2 => "Mole2",
            Jme1 => "JME1",
            Jma1 => "JMA1",
            ScanMaster2 => "ScanMaster2",
            Jmc1S => "JMC1_S",
            Jmc1M => "JMC1_M",
            Jmc1L => "JMC1_L",
            Fox => "Fox",
            Unknown | Jmsm | Jmsc => return None,
        })
    }

    /// Six distance indicator levels in millimetres, when verified for the model.
    pub fn distance_levels_mm(self) -> Option<[u32; 6]> {
        match self {
            DeviceType::MooseLite | DeviceType::Jmc1M | DeviceType::Fox => Some(LEVELS_400_250),
            _ => None,
        }
    }
}

/// Model from a device serial number.
///
/// Prefix tests are case sensitive and the length is counted in characters.
pub fn device_type_from_sn(sn: &str) -> DeviceType {
    let len = sn.chars().count();
    if sn.starts_with("CRS1") && len == 10 {
        return DeviceType::CrScan01;
    }
    if sn.starts_with("CRSL") && len == 11 {
        return DeviceType::CrScanLizard;
    }
    if len == 5 || len == 6 {
        return DeviceType::MagicSwift;
    }
    if len == 10 {
        if let Some((_, t)) = SN_PREFIXES.iter().find(|(p, _)| sn.starts_with(p)) {
            return *t;
        }
    }
    DeviceType::Unknown
}
