//! Unit tests for bus_diag on a simulated mixed bus: every vendor rated ok, warn, fault or no_response, the control.bus_diag/1 JSON, the dry-run plan and the watch stream.

use std::collections::VecDeque;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use quantum_control_core::can::bus_diag::{
    plan, render, render_json, snapshot, watch, BusConfig, Status, WatchOptions, SCHEMA,
};
use quantum_control_core::can::cia402::{can_frame, sdo_upload_request};
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive::{
    encode_heartbeat, encode_temperature, encode_version, AxisState,
};
use quantum_control_core::can::odrive_diag::Thresholds;
use quantum_control_core::can::{Frame, FrameBus};
use quantum_control_core::traits::IoError;

const MIXED: &str = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3\njoint 1 cia402 id=5 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3 rated=5\njoint 2 rmd id=3 mode=velocity bus=0 hz=500 speed=10\njoint 3 ak id=7 mode=position bus=0 hz=500 model=AK70-10 position=3\n";

/// A bus that answers the read queries of each vendor from canned replies and keeps periodic frames queued.
struct Bus {
    now: Instant,
    out: VecDeque<Frame>,
    periodic: Vec<Frame>,
    sent: Vec<Frame>,
    mute: bool,
}

impl Bus {
    fn new(periodic: Vec<Frame>) -> Self {
        Self {
            now: Instant::now(),
            out: periodic.iter().copied().collect(),
            periodic,
            sent: Vec::new(),
            mute: false,
        }
    }
}

fn sdo_value(node: u8, index: u16, value: u32, bytes: u8) -> Frame {
    let [i0, i1] = index.to_le_bytes();
    let v = value.to_le_bytes();
    let cmd = 0x43 | ((4 - bytes) << 2);
    can_frame(
        0x580 + u32::from(node),
        8,
        [cmd, i0, i1, 0, v[0], v[1], v[2], v[3]],
    )
}

impl FrameBus for Bus {
    fn send(&mut self, f: &Frame) -> Result<(), IoError> {
        self.sent.push(*f);
        if self.mute {
            return Ok(());
        }
        let node = ((f.id & 0x7FF) >> 5) as u8;
        if node == 1 && f.len == 0 {
            match f.id & 0x1F {
                0x00 => {
                    self.out.push_back(encode_heartbeat(1, 0, AxisState::Idle));
                    self.out
                        .push_back(encode_version(1, [4, 4, 58], [0, 6, 12], 0));
                }
                0x15 => self.out.push_back(encode_temperature(1, 36.0, 40.0)),
                _ => {}
            }
        }
        if f.id == sdo_upload_request(5, 0x6041, 0).id {
            let index = u16::from_le_bytes([f.data[1], f.data[2]]);
            match index {
                0x6041 => self.out.push_back(sdo_value(5, 0x6041, 0x1237, 2)),
                0x603F => self.out.push_back(sdo_value(5, 0x603F, 0, 2)),
                _ => {}
            }
        }
        if f.id == 0x143 && f.data[0] == 0x9A {
            self.out.push_back(Frame {
                id: 0x243,
                len: 8,
                data: [0x9A, 31, 0, 0, 0, 0, 0, 0],
                extended: false,
            });
        }
        Ok(())
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        let hit = self.out.pop_front().map(|f| (f, self.now));
        if hit.is_none() {
            self.now += timeout;
            // Periodic traffic keeps arriving while the window is open.
            self.out.extend(self.periodic.iter().copied());
            if self.out.is_empty() {
                return Ok(None);
            }
            return Ok(self.out.pop_front().map(|f| (f, self.now)));
        }
        Ok(hit)
    }
    fn now(&self) -> Instant {
        self.now
    }
}

fn ak_reply(id: u8, temp_byte: u8, error: u8) -> Frame {
    Frame {
        id: u32::from(id),
        len: 8,
        data: [id, 0x80, 0, 0x80, 0, 0, temp_byte, error],
        extended: false,
    }
}

fn cfg() -> BusConfig {
    let layout = Layout::parse(MIXED).expect("layout");
    BusConfig::from_layout(
        &layout,
        0,
        Duration::from_millis(100),
        Thresholds::default(),
    )
}

fn statuses(r: &quantum_control_core::can::bus_diag::BusReport) -> Vec<Status> {
    r.joints.iter().map(|j| j.status).collect()
}

#[test]
fn a_healthy_mixed_bus_rates_every_vendor_ok_and_emits_schema_json() {
    let mut bus = Bus::new(vec![ak_reply(7, 65, 0)]);
    let r = snapshot(&mut bus, "can0", &cfg()).unwrap();
    assert_eq!(statuses(&r), [Status::Ok; 4], "{}", render(&r));
    assert!(r.healthy());
    assert_eq!(r.joints[2].temp_c, Some(31.0));
    assert_eq!(r.joints[3].temp_c, Some(25.0));
    assert_eq!(r.joints[0].temp_c, Some(36.0));
    let v: serde_json::Value = serde_json::from_str(&render_json(&r)).expect("json");
    assert_eq!(v["schema"], SCHEMA);
    assert_eq!(v["healthy"], true);
    assert_eq!(v["joints"][1]["vendor"], "cia402");
    assert_eq!(v["joints"][1]["state"], "operation enabled");
}

#[test]
fn faults_warnings_and_silence_are_told_apart() {
    // AK reports an error flag, repeated on every periodic frame.
    let mut bus = Bus::new(vec![ak_reply(7, 70, 2)]);
    let mut c = cfg();
    c.joints.retain(|(_, j)| {
        j.id != 1 || !matches!(j.vendor, quantum_control_core::can::layout::Vendor::Odrive)
    });
    // Drop the ODrive so the listen path without ODrive joints is exercised too.
    let r = snapshot(&mut bus, "can0", &c).unwrap();
    assert_eq!(
        statuses(&r),
        [Status::Ok, Status::Ok, Status::Fault],
        "{}",
        render(&r)
    );
    assert!(!r.healthy());
    assert_eq!(r.joints[2].findings, ["error flag 2"]);

    // Silence: a bus where no drive answers rates every joint no_response.
    let mut silent = Bus::new(vec![]);
    silent.mute = true;
    let r = snapshot(&mut silent, "can0", &cfg()).unwrap();
    assert_eq!(statuses(&r), [Status::NoResponse; 4], "{}", render(&r));

    // A CiA 402 drive that is switched on but not enabled warns; a faulted statusword faults.
    let layout = Layout::parse(MIXED).unwrap();
    let mut c =
        BusConfig::from_layout(&layout, 0, Duration::from_millis(50), Thresholds::default());
    c.joints
        .retain(|(_, j)| j.vendor == quantum_control_core::can::layout::Vendor::Cia402);
    let mut bus = Bus::new(vec![can_frame(0x185, 8, [0x23, 0x02, 0, 0, 0, 0, 0, 0])]);
    let r = snapshot(&mut bus, "can0", &c).unwrap();
    assert_eq!(statuses(&r), [Status::Warn], "{}", render(&r));
    let mut bus = Bus::new(vec![can_frame(0x185, 8, [0x08, 0x02, 0, 0, 0, 0, 0, 0])]);
    let r = snapshot(&mut bus, "can0", &c).unwrap();
    assert_eq!(statuses(&r), [Status::Fault], "{}", render(&r));
}

#[test]
fn the_plan_lists_each_joint_and_watch_streams_count_lines() {
    let p = plan("can0", &cfg());
    for want in [
        "joint 0 odrive id=1",
        "joint 1 cia402 id=5",
        "joint 2 rmd id=3",
        "joint 3 ak id=7",
        "nothing sent",
    ] {
        assert!(p.contains(want), "missing {want}\n{p}");
    }
    let mut bus = Bus::new(vec![ak_reply(7, 65, 0)]);
    let mut out = Vec::new();
    let s = watch(
        &mut bus,
        "can0",
        &cfg(),
        WatchOptions {
            interval: Duration::from_millis(10),
            count: Some(2),
        },
        &AtomicBool::new(false),
        &mut out,
        |_| {},
    )
    .unwrap();
    assert_eq!((s.samples, s.unhealthy), (2, 0));
    let text = String::from_utf8(out).unwrap();
    assert_eq!(text.lines().count(), 2);
    for line in text.lines() {
        let v: serde_json::Value = serde_json::from_str(line).unwrap();
        assert_eq!(v["schema"], SCHEMA);
    }
}

#[test]
fn summary_counts_statuses_and_temperature_limits_apply_to_every_vendor() {
    let mut bus = Bus::new(vec![ak_reply(7, 65, 0)]);
    let r = snapshot(&mut bus, "can0", &cfg()).unwrap();
    assert_eq!(
        r.summary(),
        quantum_control_core::can::bus_diag::Summary {
            total: 4,
            ok: 4,
            warn: 0,
            fault: 0,
            no_response: 0
        }
    );
    assert!(render(&r).contains("summary: total=4 ok=4 warn=0 fault=0 no_response=0"));
    let v: serde_json::Value = serde_json::from_str(&render_json(&r)).unwrap();
    assert_eq!(v["summary"]["total"], 4);
    assert_eq!(v["summary"]["ok"], 4);

    // AK at 25 C and RMD at 31 C: a 28 C limit faults only the RMD; the ODrive FET is 36 C.
    let mut c = cfg();
    c.max_temp_c = Some(28.0);
    let mut bus = Bus::new(vec![ak_reply(7, 65, 0)]);
    let r = snapshot(&mut bus, "can0", &c).unwrap();
    let s = r.summary();
    assert_eq!((s.fault, s.ok), (2, 2), "{}", render(&r));
    assert!(
        r.joints[2]
            .findings
            .iter()
            .any(|f| f.contains("temp 31.0 C above max 28.0 C")),
        "{}",
        render(&r)
    );
    assert!(
        r.joints[0]
            .findings
            .iter()
            .any(|f| f.contains("above max 28.0 C")),
        "{}",
        render(&r)
    );
    assert_eq!(r.joints[3].status, Status::Ok);

    // Silent joints are counted as no_response and not judged against limits.
    let mut silent = Bus::new(vec![]);
    silent.mute = true;
    let r = snapshot(&mut silent, "can0", &c).unwrap();
    assert_eq!(r.summary().no_response, 4);
}
