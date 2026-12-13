//! ODrive flat-endpoint ids of the parameters this crate writes over CAN (only `axis0.config.can.iq_msg_rate_ms`), per firmware and hardware version, so bring-up picks the ids of the drive it actually talks to and refuses a version whose ids it does not know.

use std::time::Duration;

use super::odrive::decode_version;
use super::{Frame, FrameBus};

/// Where the ids come from: the `flat_endpoints.json` published with each public firmware build, linked from https://docs.odriverobotics.com/releases/firmware.
pub const SOURCE: &str =
    "https://odrive-cdn.nyc3.digitaloceanspaces.com/releases/firmware/<build>/flat_endpoints.json";

/// A drive's version as Get_Version reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Version {
    pub hw: [u8; 3],
    pub fw: [u8; 3],
    /// Non-zero on a build that is not a release; its endpoints may differ from the release's.
    pub unreleased: u8,
}

/// The endpoint ids of one firmware and hardware version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Endpoints {
    pub version: Version,
    /// `axis0.config.can.iq_msg_rate_ms` (uint32, ms).
    pub iq_msg_rate_ms: u16,
}

const fn row(hw: [u8; 3], fw: [u8; 3], iq_msg_rate_ms: u16) -> Endpoints {
    Endpoints {
        version: Version {
            hw,
            fw,
            unreleased: 0,
        },
        iq_msg_rate_ms,
    }
}

const PRO: [u8; 3] = [4, 4, 58];
const S1: [u8; 3] = [5, 2, 0];
const HW61: [u8; 3] = [6, 1, 0];
const HW62: [u8; 3] = [6, 2, 0];
const HW70: [u8; 3] = [7, 0, 0];

/// Every public build from 0.6.7 to 0.6.12 whose `flat_endpoints.json` is published (earlier 0.6 builds publish none). Builds
/// 0.6.9-1, 0.6.11-1 and 0.6.12-1 carry the same ids as 0.6.9, 0.6.11 and 0.6.12 and report the same version.
pub const TABLE: &[Endpoints] = &[
    row(PRO, [0, 6, 7], 251),
    row(S1, [0, 6, 7], 241),
    row(PRO, [0, 6, 8], 244),
    row(S1, [0, 6, 8], 234),
    row(PRO, [0, 6, 9], 251),
    row(S1, [0, 6, 9], 241),
    row(HW61, [0, 6, 9], 228),
    row(PRO, [0, 6, 10], 256),
    row(S1, [0, 6, 10], 246),
    row(HW61, [0, 6, 10], 233),
    row(HW62, [0, 6, 10], 233),
    row(PRO, [0, 6, 11], 276),
    row(S1, [0, 6, 11], 266),
    row(HW61, [0, 6, 11], 253),
    row(HW62, [0, 6, 11], 253),
    row(HW70, [0, 6, 11], 260),
    row(PRO, [0, 6, 12], 300),
    row(S1, [0, 6, 12], 286),
    row(HW61, [0, 6, 12], 269),
    row(HW62, [0, 6, 12], 269),
    row(HW70, [0, 6, 12], 284),
];

/// Why a drive's endpoints are unknown.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Unknown {
    /// No reply to Get_Version within the timeout.
    NoReply,
    /// The drive answered, but no table row matches.
    NotInTable(Version),
    Bus(String),
}

impl std::fmt::Display for Unknown {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoReply => write!(f, "the ODrive did not answer Get_Version"),
            Self::Bus(e) => write!(f, "bus error while asking for the ODrive version: {e}"),
            Self::NotInTable(v) => write!(
                f,
                "ODrive firmware {}.{}.{}{} on hardware {}.{}.{} is not in the endpoint table (supported: firmware 0.6.7 to 0.6.12 release builds); add its ids from {SOURCE} before writing parameters",
                v.fw[0],
                v.fw[1],
                v.fw[2],
                if v.unreleased != 0 { " (unreleased build)" } else { "" },
                v.hw[0],
                v.hw[1],
                v.hw[2]
            ),
        }
    }
}

/// The endpoints of a drive that reports `version`; an unreleased build or a version not in the table is refused.
pub fn lookup(version: Version) -> Result<Endpoints, Unknown> {
    TABLE
        .iter()
        .find(|e| {
            version.unreleased == 0 && e.version.hw == version.hw && e.version.fw == version.fw
        })
        .copied()
        .ok_or(Unknown::NotInTable(version))
}

/// Get_Version request: an empty frame with command id 0x00, as ODrive's own `can_param_access.py` sends it.
pub fn version_request(node: u8) -> Frame {
    Frame {
        id: u32::from(node) << 5,
        len: 0,
        data: [0; 8],
        extended: false,
    }
}

/// Asks the drive at `node` for its version and returns the endpoints of that version. Frames other than its Get_Version reply are skipped.
pub fn read_endpoints<B: FrameBus>(
    bus: &mut B,
    node: u8,
    timeout: Duration,
) -> Result<Endpoints, Unknown> {
    bus.send(&version_request(node))
        .map_err(|e| Unknown::Bus(e.kind.to_string()))?;
    let deadline = bus.now() + timeout;
    loop {
        let left = deadline.saturating_duration_since(bus.now());
        if left.is_zero() {
            return Err(Unknown::NoReply);
        }
        match bus.recv(left) {
            Ok(Some(f)) => {
                if let Some((n, v)) = decode_version(&f) {
                    if n == node {
                        return lookup(v);
                    }
                }
            }
            Ok(None) => return Err(Unknown::NoReply),
            Err(e) => return Err(Unknown::Bus(e.kind.to_string())),
        }
    }
}
