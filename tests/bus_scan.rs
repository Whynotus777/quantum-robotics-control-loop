//! The read-only bus scan on simulated time: it finds the drives that answer with their version and state, reports observed bus load, flags missing, extra and wrong-vendor nodes and unsupported firmware against a layout, writes JSON, and sends nothing but Get_Version.

use std::time::{Duration, Instant};

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::scan::{scan, Finding, Report};
use quantum_control_core::can::scenarios::MAX_BUS_UTILISATION;
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::simtime::SimWorld;
use quantum_control_core::can::{Frame, FrameBus};
use quantum_control_core::traits::IoError;

const BUDGET: BusBudget = BusBudget::new(1_000_000, MAX_BUS_UTILISATION);
const FW_0_6_12: ([u8; 3], [u8; 3], u8) = ([4, 4, 58], [0, 6, 12], 0);

/// A bus that records every frame the scan transmits.
struct Recording<B> {
    inner: B,
    sent: Vec<Frame>,
}

impl<B: FrameBus> FrameBus for Recording<B> {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        self.sent.push(*frame);
        self.inner.send(frame)
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        self.inner.recv_stamped(timeout)
    }
    fn now(&self) -> Instant {
        self.inner.now()
    }
}

fn layout(joints: &[&str]) -> Layout {
    let mut text = String::from("layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n");
    for (i, j) in joints.iter().enumerate() {
        let (vendor, id) = j.split_once(':').unwrap();
        let tail = match vendor {
            "odrive" => "mode=torque kp=40 kd=2 torque=3",
            _ => "mode=velocity speed=10",
        };
        text += &format!("joint {i} {vendor} id={id} {tail} bus=0 hz=500\n");
    }
    Layout::parse(&text).expect("layout")
}

fn run(nodes: &[u8], version: ([u8; 3], [u8; 3], u8), joints: &[&str]) -> (Report, Vec<Frame>) {
    let world = SimWorld::new(
        1,
        BUDGET,
        &vec![0; nodes.len()],
        nodes,
        SimOdriveConfig {
            version,
            ..SimOdriveConfig::default()
        },
        (0.02, 0.05),
    );
    let mut bus = Recording {
        inner: world.endpoint(0, true),
        sent: vec![],
    };
    let report = scan(
        &mut bus,
        &layout(joints).joints,
        BUDGET,
        Duration::from_millis(300),
    )
    .expect("scan");
    (report, bus.sent)
}

#[test]
fn a_bus_that_matches_the_layout_is_reported_with_firmware_state_and_load() {
    let (r, _) = run(&[1, 2], FW_0_6_12, &["odrive:1", "odrive:2"]);
    assert!(r.matches(), "{:?}", r.findings);
    let ids: Vec<u8> = r.nodes.iter().map(|n| n.id).collect();
    assert_eq!(ids, [1, 2]);
    for n in &r.nodes {
        assert_eq!(n.vendor, "odrive");
        assert_eq!(n.version.unwrap().fw, [0, 6, 12]);
        assert_eq!(n.error, Some(0));
        assert!(n.state.is_some());
    }
    assert!(r.load > 0.0 && r.load < 0.2, "load {}", r.load);
    let json = r.to_json();
    assert!(json.contains("\"firmware\":\"0.6.12\"") && json.contains("\"matches\":true"));
}

#[test]
fn a_missing_a_wrong_vendor_and_an_extra_node_are_each_flagged() {
    let (r, _) = run(
        &[1, 2, 4, 5],
        FW_0_6_12,
        &["odrive:1", "odrive:2", "odrive:3", "rmd:4"],
    );
    assert_eq!(
        r.findings,
        [
            Finding::Missing {
                vendor: "odrive",
                id: 3
            },
            Finding::VendorMismatch {
                id: 4,
                expected: "rmd",
                found: "odrive"
            },
            Finding::Extra {
                vendor: "odrive",
                id: 5
            },
        ]
    );
    let json = r.to_json();
    for kind in ["missing", "vendor_mismatch", "extra"] {
        assert!(json.contains(&format!("\"kind\":\"{kind}\"")), "{json}");
    }
}

#[test]
fn firmware_outside_the_endpoint_table_is_flagged() {
    let (r, _) = run(&[1], ([4, 4, 58], [0, 6, 6], 0), &["odrive:1"]);
    assert!(matches!(
        r.findings[..],
        [Finding::FirmwareNotSupported { id: 1, .. }]
    ));
}

#[test]
fn the_scan_transmits_only_version_queries_and_only_to_odrive_nodes() {
    let (_, sent) = run(&[1, 7], FW_0_6_12, &["odrive:1", "rmd:3"]);
    assert!(!sent.is_empty());
    for f in &sent {
        let node = f.id >> 5;
        assert!(
            f.id & 0x1F == 0 && f.len == 0 && [1, 7].contains(&node),
            "not a Get_Version to a known ODrive: {f:?}"
        );
    }
    let nodes: std::collections::BTreeSet<u32> = sent.iter().map(|f| f.id >> 5).collect();
    assert_eq!(nodes, [1, 7].into(), "each node is asked once");
    assert_eq!(sent.len(), 2);
}
