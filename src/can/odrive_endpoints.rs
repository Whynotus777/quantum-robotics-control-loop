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

/// The unmodified 'flat_endpoints.json' files ODrive published for firmware 0.6.12-1 (see vendor/odrive/README.md), by hardware version.
const BUNDLED: [([u8; 3], &str); 5] = [
    (
        [4, 4, 58],
        include_str!("../../vendor/odrive/flat_endpoints_0.6.12-1_hw4.4.58.json"),
    ),
    (
        [5, 2, 0],
        include_str!("../../vendor/odrive/flat_endpoints_0.6.12-1_hw5.2.0.json"),
    ),
    (
        [6, 1, 0],
        include_str!("../../vendor/odrive/flat_endpoints_0.6.12-1_hw6.1.0.json"),
    ),
    (
        [6, 2, 0],
        include_str!("../../vendor/odrive/flat_endpoints_0.6.12-1_hw6.2.0.json"),
    ),
    (
        [7, 0, 0],
        include_str!("../../vendor/odrive/flat_endpoints_0.6.12-1_hw7.0.0.json"),
    ),
];

/// The value of '--endpoints' that selects the vendored file of the drive's own firmware and hardware.
pub const BUNDLED_SPEC: &str = "bundled";

/// The vendored file for a drive that reports firmware 0.6.12 on one of the bundled hardware versions.
pub fn bundled_flat(version: Version) -> Option<&'static str> {
    BUNDLED
        .iter()
        .find(|(hw, _)| *hw == version.hw && version.fw == [0, 6, 12])
        .map(|(_, json)| *json)
}

/// 'spec' is either the text of a flat_endpoints.json or [BUNDLED_SPEC]; the latter resolves to the vendored file of 'version'.
pub fn resolve_flat(spec: &str, version: Version) -> Result<&str, String> {
    if spec != BUNDLED_SPEC {
        return Ok(spec);
    }
    bundled_flat(version).ok_or_else(|| {
        format!(
            "no vendored endpoints file for firmware {}.{}.{} on hardware {}.{}.{} (bundled: 0.6.12-1); give this build's flat_endpoints.json",
            version.fw[0], version.fw[1], version.fw[2], version.hw[0], version.hw[1], version.hw[2]
        )
    })
}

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

/// The firmware the vendored endpoint files and the rest of this crate's bring-up were checked against: 0.6.12, whose release and 0.6.12-1 both report 0.6.12.
pub const GATED_FIRMWARE: [u8; 3] = [0, 6, 12];

/// The commissioning firmware gate: refuses an unreleased build or any firmware other than [GATED_FIRMWARE].
pub fn firmware_gate(version: Version) -> Result<(), String> {
    let [a, b, c] = version.fw;
    match (version.unreleased, version.fw == GATED_FIRMWARE) {
        (0, true) => Ok(()),
        (0, false) => Err(format!(
            "firmware {a}.{b}.{c} is not one this crate was checked against (0.6.12 or 0.6.12-1); update the drive or use another bring-up path"
        )),
        _ => Err(format!(
            "firmware {a}.{b}.{c} is an unreleased build; only the 0.6.12 and 0.6.12-1 releases are accepted"
        )),
    }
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
    lookup(read_version(bus, node, timeout)?)
}

/// Asks the drive at 'node' for its version. Frames other than its Get_Version reply are skipped.
pub fn read_version<B: FrameBus>(
    bus: &mut B,
    node: u8,
    timeout: Duration,
) -> Result<Version, Unknown> {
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
                        return Ok(v);
                    }
                }
            }
            Ok(None) => return Err(Unknown::NoReply),
            Err(e) => return Err(Unknown::Bus(e.kind.to_string())),
        }
    }
}

/// The flat-endpoint ids of the ODrive watchdog parameters of axis 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Watchdog {
    /// 'axis0.config.enable_watchdog' (bool).
    pub enable: u16,
    /// 'axis0.config.watchdog_timeout' (float, seconds).
    pub timeout: u16,
}

/// The flat-endpoint id of the parameter 'name' (of type 'kind') in the text of a 'flat_endpoints.json', refused unless the file belongs to the firmware and hardware 'version' the drive reported (the ids differ between builds) and the parameter has the type this crate writes.
pub fn endpoint_id(json: &str, version: Version, name: &str, kind: &str) -> Result<u16, String> {
    let doc: serde_json::Value =
        serde_json::from_str(json).map_err(|e| format!("endpoints file: {e}"))?;
    let text = |key: &str| doc[key].as_str().unwrap_or_default().to_string();
    let fw = text("fw_version");
    let want_fw = format!("{}.{}.{}", version.fw[0], version.fw[1], version.fw[2]);
    let want_hw = format!("{}.{}.{}", version.hw[0], version.hw[1], version.hw[2]);
    if fw.split('-').next() != Some(want_fw.as_str()) || text("hw_version") != want_hw {
        return Err(format!(
            "the endpoints file is for firmware {fw} on hardware {}, the drive reports {want_fw} on {want_hw}",
            text("hw_version")
        ));
    }
    let e = &doc["endpoints"][name];
    match (
        e["id"].as_u64().and_then(|i| u16::try_from(i).ok()),
        e["type"].as_str(),
    ) {
        (Some(id), Some(t)) if t == kind => Ok(id),
        _ => Err(format!("the endpoints file has no {kind} parameter {name}")),
    }
}

/// The ids of the ODrive watchdog parameters of axis 0 from the text of a 'flat_endpoints.json' (see [endpoint_id]).
pub fn watchdog_from_flat(json: &str, version: Version) -> Result<Watchdog, String> {
    Ok(Watchdog {
        enable: endpoint_id(json, version, "axis0.config.enable_watchdog", "bool")?,
        timeout: endpoint_id(json, version, "axis0.config.watchdog_timeout", "float")?,
    })
}

/// The id of 'axis0.config.can.iq_msg_rate_ms', which switches on the drive's Get_Iq stream, from the text of a 'flat_endpoints.json'.
pub fn iq_rate_from_flat(json: &str, version: Version) -> Result<u16, String> {
    endpoint_id(json, version, "axis0.config.can.iq_msg_rate_ms", "uint32")
}
