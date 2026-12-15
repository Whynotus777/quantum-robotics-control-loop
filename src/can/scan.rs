//! Read-only bus scan: listens on one CAN interface, asks ODrive, RMD and CANopen nodes read-only questions (ODrive Get_Version, RMD read-status 0x9A, SDO uploads of the CANopen identity), identifies drives by what they send, and compares them with a layout, so day-one bring-up shows what is wired before any motion is commanded.

use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

use super::ak_servo::ServoScale;
use super::bus_load::BusBudget;
use super::cia402::{
    decode_sdo_reply, sdo_upload_request, SdoReply, DEVICE_TYPE, EMCY, HEARTBEAT, IDENTITY, TPDO1,
    TPDO2,
};
use super::cubemars::{Gains, Range};
use super::layout::{Joint, Vendor};
use super::myactuator::RMD_X8_NM_PER_A;
use super::odrive::decode_version;
use super::odrive_endpoints::{lookup, version_request, Version};
use super::{Ak, AkServo, Frame, FrameBus, GenericV1, JointCodec, Rmd, Rx};
use crate::traits::IoError;

const CMD_HEARTBEAT: u32 = 0x01;
const CMD_ESTIMATES: u32 = 0x09;
const CMD_IQ: u32 = 0x14;
/// ODrive CANSimple axis states that name a state worth printing; any other value prints as its number.
const STATE_IDLE: u8 = 1;
const STATE_CLOSED_LOOP: u8 = 8;
/// Ids tried for the vendors whose codecs are built over a fixed id list.
const IDS: usize = 16;

/// What the layout calls a vendor.
pub fn vendor_name(v: Vendor) -> &'static str {
    match v {
        Vendor::Odrive => "odrive",
        Vendor::Ak => "ak",
        Vendor::AkServo => "ak-servo",
        Vendor::Rmd => "rmd",
        Vendor::Cia402 => "cia402",
        Vendor::Generic => "generic",
    }
}

/// The CANopen identity of a node: device type (0x1000) and the identity object (0x1018).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Identity {
    pub device_type: Option<u32>,
    pub vendor_id: Option<u32>,
    pub product_code: Option<u32>,
    pub revision: Option<u32>,
    pub serial: Option<u32>,
}

impl Identity {
    fn set(&mut self, slot: usize, v: u32) {
        *[
            &mut self.device_type,
            &mut self.vendor_id,
            &mut self.product_code,
            &mut self.revision,
            &mut self.serial,
        ][slot] = Some(v);
    }

    /// The device profile number in the low word of the device type; 402 for a drive.
    pub fn profile(&self) -> Option<u16> {
        self.device_type.map(|t| t as u16)
    }
}

/// The objects read from a CANopen node, in order.
const IDENTITY_READS: [(u16, u8); 5] = [
    (DEVICE_TYPE, 0),
    (IDENTITY, 1),
    (IDENTITY, 2),
    (IDENTITY, 3),
    (IDENTITY, 4),
];

/// MyActuator RMD-X 'Read Motor Status 1 and Error Flag' (0x9A), protocol V3.91 section 2.14 (https://teika-machine.co.jp/wp-content/uploads/2024/10/RMD-X-Motor-Motion-Protocol-V3.91.pdf): it only reads temperature, voltage and error flags, and is sent to 0x140 + id.
fn rmd_status_request(id: u8) -> Frame {
    Frame {
        id: 0x140 + u32::from(id),
        len: 8,
        data: [0x9A, 0, 0, 0, 0, 0, 0, 0],
        extended: false,
    }
}

/// The reply to it (0x240 + id, data[0] = 0x9A): the node id and its 16-bit error flags (data[6..8]).
fn rmd_status(f: &Frame) -> Option<(u8, u16)> {
    let ok = !f.extended && f.len == 8 && f.data[0] == 0x9A && (0x241..=0x260).contains(&f.id);
    ok.then(|| {
        (
            (f.id - 0x240) as u8,
            u16::from_le_bytes([f.data[6], f.data[7]]),
        )
    })
}

/// Any RMD reply for ids 1..=16 (0x241..=0x250, data[0] the command it answers: status, torque, speed, position): a drive that is already being commanded answers on its own, so the scan finds it without asking.
fn rmd_node(f: &Frame) -> Option<u8> {
    let known = [0x9A, 0xA1, 0xA2, 0xA4].contains(&f.data[0]);
    let ok = !f.extended && f.len == 8 && known && (0x241..=0x250).contains(&f.id);
    ok.then(|| (f.id - 0x240) as u8)
}

/// The CANopen node a frame comes from: a heartbeat, or the SDO reply of a node this scan asked.
fn canopen_node(f: &Frame, queried: &BTreeSet<(&'static str, u8)>) -> Option<u8> {
    let node = (f.id & 0x7F) as u8;
    let heartbeat =
        f.id & 0x780 == HEARTBEAT && f.len == 1 && matches!(f.data[0], 0 | 4 | 5 | 0x7F);
    let reply = decode_sdo_reply(f).is_some() && queried.contains(&("cia402", node));
    (!f.extended && node != 0 && (heartbeat || reply)).then_some(node)
}

/// One drive seen on the bus.
#[derive(Debug, Clone, PartialEq)]
pub struct Node {
    pub vendor: &'static str,
    pub id: u8,
    /// ODrive only: from Get_Version.
    pub version: Option<Version>,
    /// ODrive only: Axis_Error and axis state from its heartbeat.
    pub error: Option<u32>,
    pub state: Option<u8>,
    /// CANopen only: objects 0x1000 and 0x1018 read by SDO upload.
    pub identity: Identity,
    pub frames: u64,
}

/// A way the bus differs from the layout, or a drive reporting trouble.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    Missing {
        vendor: &'static str,
        id: u8,
    },
    Extra {
        vendor: &'static str,
        id: u8,
    },
    VendorMismatch {
        id: u8,
        expected: &'static str,
        found: &'static str,
    },
    DriveError {
        id: u8,
        error: u32,
    },
    /// The firmware is not in the endpoint table, so its parameters cannot be written (see odrive_endpoints).
    /// A CANopen node whose device type is not CiA 402.
    NotCia402 {
        id: u8,
        device_type: u32,
    },
    FirmwareNotSupported {
        id: u8,
        why: String,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    pub nodes: Vec<Node>,
    pub findings: Vec<Finding>,
    pub frames: u64,
    /// Fraction of the bus's bit rate the observed frames occupied.
    pub load: f64,
    pub seconds: f64,
}

impl Report {
    pub fn matches(&self) -> bool {
        self.findings.is_empty()
    }

    /// The report as one JSON document.
    pub fn to_json(&self) -> String {
        let nodes: Vec<String> = self.nodes.iter().map(node_json).collect();
        let findings: Vec<String> = self.findings.iter().map(finding_json).collect();
        format!(
            "{{\"matches\":{},\"frames\":{},\"seconds\":{:.3},\"bus_load\":{:.5},\"nodes\":[{}],\"findings\":[{}]}}\n",
            self.matches(),
            self.frames,
            self.seconds,
            self.load,
            nodes.join(","),
            findings.join(","),
        )
    }
}

fn version_str(v: [u8; 3]) -> String {
    format!("{}.{}.{}", v[0], v[1], v[2])
}

fn node_json(n: &Node) -> String {
    let mut s = format!(
        "{{\"vendor\":\"{}\",\"id\":{},\"frames\":{}",
        n.vendor, n.id, n.frames
    );
    if let Some(v) = n.version {
        s += &format!(
            ",\"firmware\":\"{}\",\"hardware\":\"{}\",\"unreleased\":{}",
            version_str(v.fw),
            version_str(v.hw),
            v.unreleased != 0
        );
    }
    let i = n.identity;
    for (name, v) in [
        ("device_type", i.device_type),
        ("vendor_id", i.vendor_id),
        ("product_code", i.product_code),
        ("revision", i.revision),
        ("serial", i.serial),
    ] {
        if let Some(v) = v {
            s += &format!(",\"{name}\":{v}");
        }
    }
    if let Some(e) = n.error {
        s += &format!(",\"error\":{e}");
    }
    if let Some(st) = n.state {
        s += &format!(",\"state\":\"{}\"", state_name(st));
    }
    s + "}"
}

fn finding_json(f: &Finding) -> String {
    match f {
        Finding::Missing { vendor, id } => {
            format!("{{\"kind\":\"missing\",\"vendor\":\"{vendor}\",\"id\":{id}}}")
        }
        Finding::Extra { vendor, id } => {
            format!("{{\"kind\":\"extra\",\"vendor\":\"{vendor}\",\"id\":{id}}}")
        }
        Finding::VendorMismatch { id, expected, found } => format!(
            "{{\"kind\":\"vendor_mismatch\",\"id\":{id},\"expected\":\"{expected}\",\"found\":\"{found}\"}}"
        ),
        Finding::DriveError { id, error } => {
            format!("{{\"kind\":\"drive_error\",\"id\":{id},\"error\":{error}}}")
        }
        Finding::NotCia402 { id, device_type } => format!(
            "{{\"kind\":\"not_cia402\",\"id\":{id},\"device_type\":{device_type}}}"
        ),
        Finding::FirmwareNotSupported { id, why } => format!(
            "{{\"kind\":\"firmware_not_supported\",\"id\":{id},\"why\":\"{}\"}}",
            why.replace('\\', "\\\\").replace('"', "'")
        ),
    }
}

fn state_name(state: u8) -> String {
    match state {
        STATE_IDLE => "idle".into(),
        STATE_CLOSED_LOOP => "closed-loop".into(),
        n => format!("state-{n}"),
    }
}

/// The ODrive node a frame comes from, when it is one of the cyclic or Get_Version frames an ODrive sends.
fn odrive_node(f: &Frame) -> Option<u8> {
    let cmd = f.id & 0x1F;
    let shaped = match cmd {
        CMD_HEARTBEAT => f.len >= 5,
        CMD_ESTIMATES | CMD_IQ => f.len == 8,
        _ => return decode_version(f).map(|(node, _)| node),
    };
    (f.id <= 0x7FF && !f.extended && shaped).then_some((f.id >> 5) as u8)
}

/// Whether a frame is the emergency, TPDO1 or TPDO2 of a CiA 402 node already queried: its id (0x181 for node 1) can also read as an ODrive heartbeat of node 12 or as another vendor's frame, so the scan leaves it to the CANopen path.
fn cia402_traffic(f: &Frame, queried: &BTreeSet<(&'static str, u8)>) -> bool {
    queried.iter().any(|&(vendor, node)| {
        vendor == "cia402"
            && [EMCY, TPDO1, TPDO2]
                .iter()
                .any(|base| f.id == base + u32::from(node))
    })
}

/// The codecs of the other vendors, strictest first: a frame belongs to the first that decodes it.
struct Others {
    ak_servo: AkServo<IDS>,
    rmd: Rmd<IDS>,
    ak: Ak<IDS>,
}

impl Others {
    fn new() -> Self {
        let ids: [u8; IDS] = std::array::from_fn(|i| i as u8 + 1);
        Self {
            ak_servo: AkServo::new(ids, ServoScale::AK70_10).expect("ids 1..=16"),
            rmd: Rmd::new(ids, RMD_X8_NM_PER_A, 0).expect("ids 1..=16"),
            ak: Ak::new(ids, Range::AK70_10, Gains::default()).expect("ids 1..=16"),
        }
    }

    fn classify(&self, f: &Frame) -> Option<(&'static str, u8)> {
        fn joint(rx: Option<Rx>) -> Option<u8> {
            match rx? {
                Rx::Feedback(j, _) | Rx::Health(j) | Rx::Fault(j) | Rx::Torque(j, _) => {
                    Some(j as u8 + 1)
                }
            }
        }
        joint(self.ak_servo.decode(f))
            .map(|id| ("ak-servo", id))
            .or_else(|| joint(self.rmd.decode(f)).map(|id| ("rmd", id)))
            .or_else(|| joint(self.ak.decode(f)).map(|id| ("ak", id)))
            .or_else(|| joint(GenericV1.decode(f)).map(|id| ("generic", id)))
    }
}

/// Listens for `window` and reports what answered, against the joints of the layout on this bus.
/// Sends only those read queries, and only to nodes the layout names or that already announced themselves (an ODrive frame, a CANopen heartbeat). AK, AK servo and generic drives are identified passively, so one that does not stream feedback by itself is reported missing.
pub fn scan<B: FrameBus>(
    bus: &mut B,
    expected: &[Joint],
    budget: BusBudget,
    window: Duration,
) -> Result<Report, IoError> {
    let start = bus.now();
    let end = start + window;
    let others = Others::new();
    let mut nodes: BTreeMap<(&'static str, u8), Node> = BTreeMap::new();
    let mut queried: BTreeSet<(&'static str, u8)> = BTreeSet::new();
    // CANopen identity objects are read one at a time (an SDO server answers one request before the next): the position in IDENTITY_READS each node is at.
    let mut canopen_next: BTreeMap<u8, usize> = BTreeMap::new();
    fn ask<B: FrameBus>(
        bus: &mut B,
        key: (&'static str, u8),
        frame: Frame,
        queried: &mut BTreeSet<(&'static str, u8)>,
    ) -> Result<(), IoError> {
        if queried.insert(key) {
            bus.send(&frame)
        } else {
            Ok(())
        }
    }
    for j in expected {
        match j.vendor {
            Vendor::Odrive => ask(bus, ("odrive", j.id), version_request(j.id), &mut queried)?,
            Vendor::Rmd => ask(bus, ("rmd", j.id), rmd_status_request(j.id), &mut queried)?,
            Vendor::Cia402 => {
                canopen_next.insert(j.id, 1);
                let (index, sub) = IDENTITY_READS[0];
                ask(
                    bus,
                    ("cia402", j.id),
                    sdo_upload_request(j.id, index, sub),
                    &mut queried,
                )?;
            }
            _ => {}
        }
    }
    let (mut frames, mut bits) = (0u64, 0u64);
    while let Some(left) = end
        .checked_duration_since(bus.now())
        .filter(|d| !d.is_zero())
    {
        let Some(f) = bus.recv(left)? else { break };
        frames += 1;
        bits += budget.wire_bits(&f);
        if cia402_traffic(&f, &queried) {
            continue;
        }
        let found = if let Some(id) = rmd_node(&f) {
            ("rmd", id)
        } else if let Some(id) = canopen_node(&f, &queried) {
            ("cia402", id)
        } else if let Some(id) = odrive_node(&f) {
            ("odrive", id)
        } else if let Some(found) = others.classify(&f) {
            found
        } else {
            continue;
        };
        let node = nodes.entry(found).or_insert(Node {
            vendor: found.0,
            id: found.1,
            version: None,
            error: None,
            state: None,
            identity: Identity::default(),
            frames: 0,
        });
        node.frames += 1;
        match found.0 {
            "rmd" => {
                if let Some((_, e)) = rmd_status(&f) {
                    node.error = Some(u32::from(e));
                }
            }
            "cia402" => {
                let reply = decode_sdo_reply(&f);
                if let Some((_, index, sub, SdoReply::Value(v))) = reply {
                    if let Some(slot) = IDENTITY_READS.iter().position(|&k| k == (index, sub)) {
                        node.identity.set(slot, v);
                    }
                }
                // The first read goes out on discovery (or with the layout's queries); each later one answers a reply.
                if reply.is_some() || queried.insert(found) {
                    let at = canopen_next.entry(found.1).or_insert(0);
                    if let Some(&(index, sub)) = IDENTITY_READS.get(*at) {
                        bus.send(&sdo_upload_request(found.1, index, sub))?;
                    }
                    *at += 1;
                }
            }
            "odrive" => {
                if let Some((_, v)) = decode_version(&f) {
                    node.version = Some(v);
                } else if f.id & 0x1F == CMD_HEARTBEAT {
                    node.error = Some(u32::from_le_bytes([
                        f.data[0], f.data[1], f.data[2], f.data[3],
                    ]));
                    node.state = Some(f.data[4]);
                }
                ask(bus, found, version_request(found.1), &mut queried)?;
            }
            _ => {}
        }
    }
    let seconds = bus.now().saturating_duration_since(start).as_secs_f64();
    let load = bits as f64 / (seconds * f64::from(budget.bitrate_bps)).max(1.0);
    let nodes: Vec<Node> = nodes.into_values().collect();
    Ok(Report {
        findings: compare(&nodes, expected),
        nodes,
        frames,
        load,
        seconds,
    })
}

/// Every difference between what answered and what the layout declares.
fn compare(nodes: &[Node], expected: &[Joint]) -> Vec<Finding> {
    let mut out = Vec::new();
    for j in expected {
        let want = vendor_name(j.vendor);
        if nodes.iter().any(|n| n.vendor == want && n.id == j.id) {
            continue;
        }
        out.push(match nodes.iter().find(|n| n.id == j.id) {
            Some(n) => Finding::VendorMismatch {
                id: j.id,
                expected: want,
                found: n.vendor,
            },
            None => Finding::Missing {
                vendor: want,
                id: j.id,
            },
        });
    }
    for n in nodes {
        if !expected.iter().any(|j| j.id == n.id) {
            out.push(Finding::Extra {
                vendor: n.vendor,
                id: n.id,
            });
        }
        if let Some(error) = n.error.filter(|&e| e != 0) {
            out.push(Finding::DriveError { id: n.id, error });
        }
        if let Some(t) = n
            .identity
            .device_type
            .filter(|_| n.identity.profile() != Some(402))
        {
            out.push(Finding::NotCia402 {
                id: n.id,
                device_type: t,
            });
        }
        if let Some(Err(e)) = n.version.map(lookup) {
            out.push(Finding::FirmwareNotSupported {
                id: n.id,
                why: e.to_string(),
            });
        }
    }
    out
}
