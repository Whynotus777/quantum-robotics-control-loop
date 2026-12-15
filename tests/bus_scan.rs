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
fn the_scan_transmits_only_read_queries_and_only_to_nodes_it_knows() {
    let (_, sent) = run(&[1, 7], FW_0_6_12, &["odrive:1", "rmd:3"]);
    let mut seen: Vec<(u32, u8, u8)> = sent.iter().map(|f| (f.id, f.len, f.data[0])).collect();
    seen.sort_unstable();
    // Get_Version to ODrive nodes 1 and 7 (7 after its heartbeat), each once, and RMD 'read status 1' (0x9A) to id 3.
    assert_eq!(seen, [(0x20, 0, 0), (0xE0, 0, 0), (0x143, 8, 0x9A)]);
}

/// A bus with one RMD drive that answers 'read status 1' with the given error flags.
struct Rmd {
    now: Instant,
    reply: Option<Frame>,
    error_flags: u16,
}

impl FrameBus for Rmd {
    fn send(&mut self, f: &Frame) -> Result<(), IoError> {
        if f.id == 0x143 && f.data[0] == 0x9A {
            let [lo, hi] = self.error_flags.to_le_bytes();
            let data = [0x9A, 0x32, 0, 1, 0xE5, 0x01, lo, hi];
            self.reply = Some(Frame {
                id: 0x243,
                len: 8,
                data,
                extended: false,
            });
        }
        Ok(())
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        let hit = self.reply.take().map(|f| (f, self.now));
        self.now += if hit.is_some() {
            Duration::ZERO
        } else {
            timeout
        };
        Ok(hit)
    }
    fn now(&self) -> Instant {
        self.now
    }
}

#[test]
fn an_idle_rmd_drive_is_found_by_its_status_query_and_its_error_flags_are_reported() {
    let mut bus = Rmd {
        now: Instant::now(),
        reply: None,
        error_flags: 0x0004,
    };
    let r = scan(
        &mut bus,
        &layout(&["rmd:3"]).joints,
        BUDGET,
        Duration::from_millis(100),
    )
    .unwrap();
    assert_eq!(
        (r.nodes[0].vendor, r.nodes[0].id, r.nodes[0].error),
        ("rmd", 3, Some(4))
    );
    assert_eq!(r.findings, [Finding::DriveError { id: 3, error: 4 }]);
    let mut bus = Rmd {
        error_flags: 0,
        ..bus
    };
    let r = scan(
        &mut bus,
        &layout(&["rmd:3"]).joints,
        BUDGET,
        Duration::from_millis(100),
    )
    .unwrap();
    assert!(r.matches(), "{:?}", r.findings);
}

/// A bus whose only traffic is one CiA 402 drive's TPDO1, which for node 1 has the id of an ODrive node 12 heartbeat.
struct Tpdo {
    now: Instant,
}

impl FrameBus for Tpdo {
    fn send(&mut self, _: &Frame) -> Result<(), IoError> {
        Ok(())
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        self.now += Duration::from_millis(1).min(timeout);
        let tpdo1 = Frame {
            id: 0x181,
            len: 8,
            data: [0x37, 0x02, 0, 0, 0, 0, 0, 0],
            extended: false,
        };
        Ok(Some((tpdo1, self.now)))
    }
    fn now(&self) -> Instant {
        self.now
    }
}

#[test]
fn a_cia402_nodes_tpdo1_is_not_taken_for_an_odrive_node_12_heartbeat() {
    let layout = Layout::parse("layout 2\nloop_hz 250\ndetection fast\nbus 0 classic 1000000\njoint 0 cia402 id=1 mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 rated=5\n").expect("layout");
    let mut bus = Tpdo {
        now: Instant::now(),
    };
    let r = scan(&mut bus, &layout.joints, BUDGET, Duration::from_millis(100)).unwrap();
    assert!(
        r.nodes.iter().all(|n| n.vendor != "odrive"),
        "found {:?}",
        r.nodes.iter().map(|n| (n.vendor, n.id)).collect::<Vec<_>>()
    );
    assert!(!r.findings.iter().any(|f| matches!(
        f,
        Finding::Extra {
            vendor: "odrive",
            ..
        }
    )));
}
