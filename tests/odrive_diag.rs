//! Unit tests for odrive_diag against a simulated bus: healthy snapshot, faulted drive (undervoltage, overtemp, decoded error bits), missing node, control.odrive_diag/1 JSON schema, and guarded SaveConfiguration/ClearErrors.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive::{
    encode_bus_voltage_current, encode_error, encode_estimates, encode_heartbeat, encode_iq,
    encode_temperature, encode_version, AxisState,
};
use quantum_control_core::can::odrive_diag::{
    clear_errors, default_interface, format_skipped, nodes_from_layout, plan, render, render_json,
    save_config, snapshot, watch, DiagConfig, Thresholds, WatchOptions, WatchSummary, SCHEMA,
};
use quantum_control_core::can::{Frame, FrameBus};
use quantum_control_core::traits::IoError;

struct FakeDrive {
    node: u8,
    fw: [u8; 3],
    error: u32,
    vbus: f32,
    ibus: f32,
    fet_c: f32,
    motor_c: f32,
}

struct Bus {
    now: Instant,
    drives: Vec<FakeDrive>,
    out: VecDeque<Frame>,
    sent: Vec<Frame>,
}

impl Bus {
    fn new(drives: Vec<FakeDrive>) -> Self {
        let mut out = VecDeque::new();
        for d in &drives {
            out.push_back(encode_heartbeat(d.node, d.error, AxisState::Idle));
            out.push_back(encode_iq(d.node, 0.0, 0.1));
            out.push_back(encode_estimates(d.node, 1.25, 0.0));
        }
        Self {
            now: Instant::now(),
            drives,
            out,
            sent: Vec::new(),
        }
    }
}

impl FrameBus for Bus {
    fn send(&mut self, f: &Frame) -> Result<(), IoError> {
        self.sent.push(*f);
        let node = ((f.id & 0x7FF) >> 5) as u8;
        let cmd = f.id & 0x1F;
        if let Some(d) = self.drives.iter().find(|d| d.node == node) {
            match cmd {
                0x00 => {
                    self.out
                        .push_back(encode_heartbeat(d.node, d.error, AxisState::Idle));
                    self.out
                        .push_back(encode_version(d.node, [4, 4, 58], d.fw, 0));
                }
                0x03 => self.out.push_back(encode_error(d.node, d.error, 0)),
                0x15 => self
                    .out
                    .push_back(encode_temperature(d.node, d.fet_c, d.motor_c)),
                0x17 => self
                    .out
                    .push_back(encode_bus_voltage_current(d.node, d.vbus, d.ibus)),
                _ => {}
            }
        }
        Ok(())
    }

    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        let hit = self.out.pop_front().map(|f| (f, self.now));
        if hit.is_none() {
            self.now += timeout;
        }
        Ok(hit)
    }

    fn now(&self) -> Instant {
        self.now
    }
}

#[test]
fn healthy_snapshot_populates_all_fields_and_emits_valid_schema_json() {
    let mut bus = Bus::new(vec![
        FakeDrive {
            node: 1,
            fw: [0, 6, 12],
            error: 0,
            vbus: 48.1,
            ibus: 0.4,
            fet_c: 34.5,
            motor_c: 38.0,
        },
        FakeDrive {
            node: 2,
            fw: [0, 6, 12],
            error: 0,
            vbus: 48.0,
            ibus: 0.3,
            fet_c: 35.0,
            motor_c: 39.2,
        },
    ]);
    let mut cfg = DiagConfig::new(vec![1, 2]);
    cfg.thresholds = Thresholds {
        min_vbus_v: Some(44.0),
        max_vbus_v: Some(54.0),
        max_fet_c: Some(75.0),
        max_motor_c: Some(85.0),
    };
    let report = snapshot(&mut bus, "can0", &cfg).unwrap();
    assert!(report.healthy(), "{}", render(&report));
    assert_eq!(report.nodes.len(), 2);
    assert_eq!(report.nodes[0].bus_voltage_v, Some(48.1));
    assert_eq!(report.nodes[1].fet_temp_c, Some(35.0));

    let v: serde_json::Value = serde_json::from_str(&render_json(&report)).expect("valid json");
    assert_eq!(v["schema"], SCHEMA);
    assert_eq!(v["healthy"], true);
    assert_eq!(v["nodes"][0]["fw"], "0.6.12");
    assert_eq!(v["nodes"][0]["bus_voltage_v"], 48.1);
}

#[test]
fn faulted_and_missing_drives_are_flagged_with_decoded_error_names() {
    let mut bus = Bus::new(vec![FakeDrive {
        node: 1,
        fw: [0, 6, 12],
        error: 0x200, // DC_BUS_UNDER_VOLTAGE
        vbus: 18.5,
        ibus: 0.1,
        fet_c: 82.0,
        motor_c: 40.0,
    }]);
    let mut cfg = DiagConfig::new(vec![1, 2]);
    cfg.thresholds = Thresholds {
        min_vbus_v: Some(24.0),
        max_vbus_v: None,
        max_fet_c: Some(75.0),
        max_motor_c: None,
    };
    let report = snapshot(&mut bus, "can0", &cfg).unwrap();
    assert!(!report.healthy());
    let text = render(&report);
    assert!(text.contains("DC_BUS_UNDER_VOLTAGE"), "{text}");
    assert!(text.contains("below min 24.00 V"), "{text}");
    assert!(text.contains("above max 75.0 C"), "{text}");
    assert!(text.contains("no heartbeat received"), "{text}");
}

#[test]
fn dry_run_plan_and_guarded_actions_behave_safely() {
    let p = plan("can0", &DiagConfig::new(vec![1, 3]));
    assert!(
        p.contains("dry run: no socket opened") && p.contains("node 1:") && p.contains("node 3:")
    );

    let mut bus = Bus::new(vec![]);
    assert!(save_config(&mut bus, 0x3f).unwrap().is_err());
    assert!(clear_errors(&mut bus, 0x3f).unwrap().is_err());
    assert!(bus.sent.is_empty());

    assert!(save_config(&mut bus, 2).unwrap().is_ok());
    assert!(clear_errors(&mut bus, 2).unwrap().is_ok());
    assert_eq!(bus.sent.len(), 2);
    assert_eq!((bus.sent[0].id, bus.sent[0].data[0]), ((2 << 5) | 0x16, 1));
    assert_eq!((bus.sent[1].id, bus.sent[1].len), ((2 << 5) | 0x18, 0));
}

#[test]
fn watch_streams_count_ndjson_lines_and_tracks_unhealthy_samples() {
    let mut bus = Bus::new(vec![FakeDrive {
        node: 1,
        fw: [0, 6, 12],
        error: 0,
        vbus: 48.0,
        ibus: 0.4,
        fet_c: 35.0,
        motor_c: 39.0,
    }]);
    let cfg = DiagConfig::new(vec![1]);
    let stop = AtomicBool::new(false);
    let mut buf = Vec::new();
    let mut sleeps = 0u32;
    let summary = watch(
        &mut bus,
        "can0",
        &cfg,
        WatchOptions {
            interval: Duration::from_millis(200),
            count: Some(3),
        },
        &stop,
        &mut buf,
        |_| sleeps += 1,
    )
    .unwrap();
    assert_eq!(
        summary,
        WatchSummary {
            samples: 3,
            unhealthy: 0
        }
    );
    let text = String::from_utf8(buf).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 3);
    for line in lines {
        let v: serde_json::Value = serde_json::from_str(line).expect("ndjson line");
        assert_eq!(v["schema"], SCHEMA);
        assert_eq!(v["healthy"], true);
    }
    let _ = sleeps;
}

#[test]
fn watch_stops_early_when_stop_flag_is_set() {
    let mut bus = Bus::new(vec![FakeDrive {
        node: 1,
        fw: [0, 6, 12],
        error: 0x200,
        vbus: 48.0,
        ibus: 0.4,
        fet_c: 35.0,
        motor_c: 39.0,
    }]);
    let cfg = DiagConfig::new(vec![1]);
    let stop = AtomicBool::new(false);
    let mut buf = Vec::new();
    let summary = watch(
        &mut bus,
        "can0",
        &cfg,
        WatchOptions {
            interval: Duration::from_millis(1000),
            count: Some(10),
        },
        &stop,
        &mut buf,
        |_| stop.store(true, Ordering::Relaxed),
    )
    .unwrap();
    assert_eq!(
        summary,
        WatchSummary {
            samples: 1,
            unhealthy: 1
        }
    );
    let text = String::from_utf8(buf).unwrap();
    assert_eq!(text.lines().count(), 1);
}

#[test]
fn nodes_from_layout_selects_odrive_and_reports_skipped_non_odrive_joints() {
    let mixed = Layout::load(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/layouts/mixed-6.layout"
    ))
    .expect("mixed-6.layout");
    let all = nodes_from_layout(&mixed, None);
    assert_eq!(all.nodes, [1, 2]);
    assert_eq!(all.skipped.len(), 4);
    let note = format_skipped(&all.skipped).unwrap();
    assert!(
        note.contains("skipped 4 non-odrive joint(s)")
            && note.contains("ak")
            && note.contains("rmd"),
        "{note}"
    );

    let bus0 = nodes_from_layout(&mixed, Some(0));
    assert_eq!(bus0.nodes, [1, 2]);
    assert!(bus0.skipped.is_empty());
    assert_eq!(default_interface(Some(0)), "can0");
    assert_eq!(default_interface(Some(2)), "can2");

    let cia_only = Layout::parse(
        "layout 2\nloop_hz 250\ndetection fast\nbus 0 classic 1000000\njoint 0 cia402 id=1 mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 rated=5\n",
    )
    .expect("cia402 layout");
    let sel = nodes_from_layout(&cia_only, None);
    assert!(sel.nodes.is_empty());
    assert_eq!(sel.skipped, [(0, "cia402", 1)]);
}
