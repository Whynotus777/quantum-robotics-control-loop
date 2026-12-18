//! Captures a schema-versioned (control.odrive_diag/1) hardware health snapshot of ODrives on a CAN bus—firmware, errors, bus voltage/current, FET/motor temperature, Iq and encoder estimates—and guards SaveConfiguration/ClearErrors frames for bring-up.

use std::fmt::Write as _;
use std::io::Write as IoWrite;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use super::layout::{Layout, Vendor};
use super::odrive::{
    axis_error_names, decode_bus_voltage_current, decode_error, decode_estimates, decode_heartbeat,
    decode_iq, decode_temperature, decode_version, encode_clear_errors,
    encode_get_bus_voltage_current_request, encode_get_error_request,
    encode_get_temperature_request, encode_reboot, RebootAction,
};
use super::odrive_endpoints::{firmware_gate, version_request, Version};
use super::scan::vendor_name;
use super::{Frame, FrameBus};
use crate::traits::IoError;

pub const SCHEMA: &str = "control.odrive_diag/1";

/// Safety thresholds evaluated against each drive's reported telemetry; `None` skips that check.
#[derive(Debug, Clone, Copy, Default)]
pub struct Thresholds {
    pub min_vbus_v: Option<f32>,
    pub max_vbus_v: Option<f32>,
    pub max_fet_c: Option<f32>,
    pub max_motor_c: Option<f32>,
}

/// ODrive node ids extracted from a layout (optionally filtered to one bus index) and any non-ODrive joints skipped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LayoutSelection {
    pub nodes: Vec<u8>,
    pub bus: Option<usize>,
    pub skipped: Vec<(usize, &'static str, u8)>,
}

/// Extracts ODrive node ids from `layout` (all buses when `bus` is `None`, or one bus index) and lists skipped non-ODrive joints.
pub fn nodes_from_layout(layout: &Layout, bus: Option<usize>) -> LayoutSelection {
    let mut nodes = Vec::new();
    let mut skipped = Vec::new();
    for (idx, j) in layout.joints.iter().enumerate() {
        if bus.is_some_and(|b| j.bus != b) {
            continue;
        }
        if j.vendor == Vendor::Odrive {
            if !nodes.contains(&j.id) {
                nodes.push(j.id);
            }
        } else {
            skipped.push((idx, vendor_name(j.vendor), j.id));
        }
    }
    LayoutSelection {
        nodes,
        bus,
        skipped,
    }
}

/// Default SocketCAN interface name for a layout bus index (`can0` when omitted).
pub fn default_interface(bus: Option<usize>) -> String {
    format!("can{}", bus.unwrap_or(0))
}

/// Compact summary of skipped non-ODrive joints, or `None` when every selected joint is an ODrive.
pub fn format_skipped(skipped: &[(usize, &'static str, u8)]) -> Option<String> {
    if skipped.is_empty() {
        return None;
    }
    let list: Vec<String> = skipped
        .iter()
        .map(|(idx, vendor, id)| format!("joint {idx} {vendor} id={id}"))
        .collect();
    Some(format!(
        "skipped {} non-odrive joint(s): {}",
        skipped.len(),
        list.join(", ")
    ))
}

/// Parameters for one read-only diagnostics snapshot.
#[derive(Debug, Clone)]
pub struct DiagConfig {
    pub nodes: Vec<u8>,
    pub window: Duration,
    pub rtr: bool,
    pub thresholds: Thresholds,
}

impl DiagConfig {
    pub fn new(nodes: Vec<u8>) -> Self {
        Self {
            nodes,
            window: Duration::from_millis(500),
            rtr: true,
            thresholds: Thresholds::default(),
        }
    }
}

/// Observed state and telemetry for one ODrive node.
#[derive(Debug, Clone)]
pub struct NodeDiag {
    pub node: u8,
    pub version: Option<Version>,
    pub heartbeat_state: Option<u8>,
    pub heartbeat_error: Option<u32>,
    pub active_errors: Option<u32>,
    pub disarm_reason: Option<u32>,
    pub bus_voltage_v: Option<f32>,
    pub bus_current_a: Option<f32>,
    pub fet_temp_c: Option<f32>,
    pub motor_temp_c: Option<f32>,
    pub iq_setpoint_a: Option<f32>,
    pub iq_measured_a: Option<f32>,
    pub position_turns: Option<f32>,
    pub velocity_turns_per_s: Option<f32>,
    pub faults: Vec<String>,
}

impl NodeDiag {
    fn empty(node: u8) -> Self {
        Self {
            node,
            version: None,
            heartbeat_state: None,
            heartbeat_error: None,
            active_errors: None,
            disarm_reason: None,
            bus_voltage_v: None,
            bus_current_a: None,
            fet_temp_c: None,
            motor_temp_c: None,
            iq_setpoint_a: None,
            iq_measured_a: None,
            position_turns: None,
            velocity_turns_per_s: None,
            faults: Vec::new(),
        }
    }

    fn evaluate(&mut self, t: &Thresholds) {
        self.faults.clear();
        if self.heartbeat_state.is_none() {
            self.faults.push("no heartbeat received".into());
        }
        if let Some(v) = self.version {
            if let Err(why) = firmware_gate(v) {
                self.faults.push(format!("firmware: {why}"));
            }
        }
        for (label, word) in [
            ("heartbeat_error", self.heartbeat_error),
            ("active_errors", self.active_errors),
            ("disarm_reason", self.disarm_reason),
        ] {
            if let Some(bits) = word.filter(|&e| e != 0) {
                let (names, unknown) = axis_error_names(bits);
                let mut desc = names.join("|");
                if unknown != 0 {
                    if !desc.is_empty() {
                        desc.push('|');
                    }
                    let _ = write!(desc, "0x{unknown:x}");
                }
                self.faults.push(format!("{label}=0x{bits:x} ({desc})"));
            }
        }
        if let Some(v) = self.bus_voltage_v {
            if let Some(min) = t.min_vbus_v.filter(|&m| v < m) {
                self.faults
                    .push(format!("vbus {v:.2} V below min {min:.2} V"));
            }
            if let Some(max) = t.max_vbus_v.filter(|&m| v > m) {
                self.faults
                    .push(format!("vbus {v:.2} V above max {max:.2} V"));
            }
        }
        if let (Some(fet), Some(max)) = (self.fet_temp_c, t.max_fet_c) {
            if fet > max {
                self.faults
                    .push(format!("fet temp {fet:.1} C above max {max:.1} C"));
            }
        }
        if let (Some(motor), Some(max)) = (self.motor_temp_c, t.max_motor_c) {
            if motor > max {
                self.faults
                    .push(format!("motor temp {motor:.1} C above max {max:.1} C"));
            }
        }
    }
}

/// Complete snapshot across every requested node.
#[derive(Debug, Clone)]
pub struct DiagReport {
    pub interface: String,
    pub window_ms: u64,
    pub frames: u64,
    pub nodes: Vec<NodeDiag>,
}

impl DiagReport {
    pub fn healthy(&self) -> bool {
        !self.nodes.is_empty() && self.nodes.iter().all(|n| n.faults.is_empty())
    }
}

/// Prints the exact CAN frames and thresholds a snapshot would use, without opening a socket.
pub fn plan(interface: &str, cfg: &DiagConfig) -> String {
    let mut out = format!(
        "odrive_diag plan for {interface} (dry run: no socket opened, nothing sent; window {} ms)
",
        cfg.window.as_millis()
    );
    for &n in &cfg.nodes {
        let base = u32::from(n) << 5;
        let _ = writeln!(
            out,
            "node {n}: query version 0x{:03x}, error 0x{:03x}, vbus 0x{:03x}, temp 0x{:03x}; listen heartbeat 0x{:03x}, estimates 0x{:03x}, iq 0x{:03x}",
            base, base | 0x03, base | 0x17, base | 0x15, base | 0x01, base | 0x09, base | 0x14
        );
    }
    let t = cfg.thresholds;
    let _ = writeln!(
        out,
        "thresholds: min_vbus={:?} max_vbus={:?} max_fet_c={:?} max_motor_c={:?}",
        t.min_vbus_v, t.max_vbus_v, t.max_fet_c, t.max_motor_c
    );
    out
}

/// Sends read-only queries to every node in `cfg.nodes`, listens for `cfg.window`, and evaluates health.
pub fn snapshot<B: FrameBus>(
    bus: &mut B,
    interface: &str,
    cfg: &DiagConfig,
) -> Result<DiagReport, IoError> {
    let mut nodes: Vec<NodeDiag> = cfg.nodes.iter().copied().map(NodeDiag::empty).collect();
    for &n in &cfg.nodes {
        bus.send(&version_request(n))?;
        bus.send(&encode_get_error_request(n, cfg.rtr))?;
        bus.send(&encode_get_bus_voltage_current_request(n, cfg.rtr))?;
        bus.send(&encode_get_temperature_request(n, cfg.rtr))?;
    }
    let end = bus.now() + cfg.window;
    let mut frames = 0u64;
    while let Some(left) = end
        .checked_duration_since(bus.now())
        .filter(|d| !d.is_zero())
    {
        let Some(f) = bus.recv(left)? else { break };
        frames += 1;
        if let Some((n, v)) = decode_version(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.version = Some(v);
            }
        } else if let Some((n, err, state)) = decode_heartbeat(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.heartbeat_error = Some(err);
                d.heartbeat_state = Some(state);
            }
        } else if let Some((n, active, disarm)) = decode_error(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.active_errors = Some(active);
                d.disarm_reason = Some(disarm);
            }
        } else if let Some((n, vbus, ibus)) = decode_bus_voltage_current(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.bus_voltage_v = Some(vbus);
                d.bus_current_a = Some(ibus);
            }
        } else if let Some((n, fet, motor)) = decode_temperature(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.fet_temp_c = Some(fet);
                d.motor_temp_c = Some(motor);
            }
        } else if let Some((n, sp, meas)) = decode_iq(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.iq_setpoint_a = Some(sp);
                d.iq_measured_a = Some(meas);
            }
        } else if let Some((n, pos, vel)) = decode_estimates(&f) {
            if let Some(d) = nodes.iter_mut().find(|d| d.node == n) {
                d.position_turns = Some(pos);
                d.velocity_turns_per_s = Some(vel);
            }
        }
    }
    for n in &mut nodes {
        n.evaluate(&cfg.thresholds);
    }
    Ok(DiagReport {
        interface: interface.to_string(),
        window_ms: cfg.window.as_millis() as u64,
        frames,
        nodes,
    })
}

/// Human-readable one-line-per-node summary followed by any faults.
pub fn render(report: &DiagReport) -> String {
    let mut out = String::new();
    for n in &report.nodes {
        let status = if n.faults.is_empty() { "OK" } else { "FAULT" };
        let fw = n
            .version
            .map(|v| format!("{}.{}.{}", v.fw[0], v.fw[1], v.fw[2]))
            .unwrap_or_else(|| "-".into());
        let state = n
            .heartbeat_state
            .map(|s| s.to_string())
            .unwrap_or_else(|| "-".into());
        let vbus = n
            .bus_voltage_v
            .map(|v| format!("{v:.2}V"))
            .unwrap_or_else(|| "-".into());
        let ibus = n
            .bus_current_a
            .map(|a| format!("{a:.2}A"))
            .unwrap_or_else(|| "-".into());
        let fet = n
            .fet_temp_c
            .map(|c| format!("{c:.1}C"))
            .unwrap_or_else(|| "-".into());
        let motor = n
            .motor_temp_c
            .map(|c| format!("{c:.1}C"))
            .unwrap_or_else(|| "-".into());
        let _ = writeln!(
            out,
            "{status:<5} node={} fw={fw} state={state} vbus={vbus} ibus={ibus} fet={fet} motor={motor}",
            n.node
        );
        for f in &n.faults {
            let _ = writeln!(out, "  fault: {f}");
        }
    }
    out
}

fn json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn opt_f32(v: Option<f32>) -> String {
    match v {
        Some(x) if x.is_finite() => format!("{x:.3}"),
        _ => "null".into(),
    }
}

fn opt_u32(v: Option<u32>) -> String {
    v.map(|x| x.to_string()).unwrap_or_else(|| "null".into())
}

/// Machine-readable JSON snapshot (schema control.odrive_diag/1).
pub fn render_json(report: &DiagReport) -> String {
    let nodes: Vec<String> = report
        .nodes
        .iter()
        .map(|n| {
            let fw = n
                .version
                .map(|v| json_str(&format!("{}.{}.{}", v.fw[0], v.fw[1], v.fw[2])))
                .unwrap_or_else(|| "null".into());
            let faults: Vec<String> = n.faults.iter().map(|f| json_str(f)).collect();
            format!(
                r#"{{"node":{},"healthy":{},"fw":{},"heartbeat_state":{},"heartbeat_error":{},"active_errors":{},"disarm_reason":{},"bus_voltage_v":{},"bus_current_a":{},"fet_temp_c":{},"motor_temp_c":{},"iq_setpoint_a":{},"iq_measured_a":{},"position_turns":{},"velocity_turns_per_s":{},"faults":[{}]}}"#,
                n.node,
                n.faults.is_empty(),
                fw,
                opt_u32(n.heartbeat_state.map(u32::from)),
                opt_u32(n.heartbeat_error),
                opt_u32(n.active_errors),
                opt_u32(n.disarm_reason),
                opt_f32(n.bus_voltage_v),
                opt_f32(n.bus_current_a),
                opt_f32(n.fet_temp_c),
                opt_f32(n.motor_temp_c),
                opt_f32(n.iq_setpoint_a),
                opt_f32(n.iq_measured_a),
                opt_f32(n.position_turns),
                opt_f32(n.velocity_turns_per_s),
                faults.join(",")
            )
        })
        .collect();
    format!(
        r#"{{"schema":"{SCHEMA}","interface":{},"window_ms":{},"frames":{},"healthy":{},"nodes":[{}]}}"#,
        json_str(&report.interface),
        report.window_ms,
        report.frames,
        report.healthy(),
        nodes.join(",")
    )
}

/// The SaveConfiguration frame (Reboot 0x16 action=1) for a node, without sending it.
pub fn plan_save_config(node: u8) -> Result<Frame, &'static str> {
    encode_reboot(node, RebootAction::SaveConfiguration)
}

/// Sends SaveConfiguration (0x16 action=1) to persist a drive's node id and parameters across power cycles.
pub fn save_config<B: FrameBus>(
    bus: &mut B,
    node: u8,
) -> Result<Result<(), &'static str>, IoError> {
    match plan_save_config(node) {
        Ok(f) => {
            bus.send(&f)?;
            Ok(Ok(()))
        }
        Err(why) => Ok(Err(why)),
    }
}

/// The Clear_Errors frame (0x18) for a node, without sending it.
pub fn plan_clear_errors(node: u8) -> Result<Frame, &'static str> {
    encode_clear_errors(node)
}

/// Sends Clear_Errors (0x18) to clear latched faults on a node.
pub fn clear_errors<B: FrameBus>(
    bus: &mut B,
    node: u8,
) -> Result<Result<(), &'static str>, IoError> {
    match plan_clear_errors(node) {
        Ok(f) => {
            bus.send(&f)?;
            Ok(Ok(()))
        }
        Err(why) => Ok(Err(why)),
    }
}

/// Cadence and optional sample limit for `watch`.
#[derive(Debug, Clone, Copy)]
pub struct WatchOptions {
    pub interval: Duration,
    pub count: Option<u64>,
}

/// Outcome of a `--watch` NDJSON telemetry stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WatchSummary {
    pub samples: u64,
    pub unhealthy: u64,
}

/// Streams `control.odrive_diag/1` NDJSON lines every `opts.interval` until `opts.count` samples are emitted or `stop` is set.
pub fn watch<B, W, F>(
    bus: &mut B,
    interface: &str,
    cfg: &DiagConfig,
    opts: WatchOptions,
    stop: &AtomicBool,
    mut out: W,
    mut sleep: F,
) -> Result<WatchSummary, IoError>
where
    B: FrameBus,
    W: IoWrite,
    F: FnMut(Duration),
{
    let mut summary = WatchSummary {
        samples: 0,
        unhealthy: 0,
    };
    while !stop.load(Ordering::Relaxed) {
        if opts.count.is_some_and(|n| summary.samples >= n) {
            break;
        }
        let started = bus.now();
        let report = snapshot(bus, interface, cfg)?;
        if !report.healthy() {
            summary.unhealthy += 1;
        }
        summary.samples += 1;
        if writeln!(out, "{}", render_json(&report))
            .and_then(|()| out.flush())
            .is_err()
        {
            return Err(IoError {
                kind: "odrive_diag output write failed",
            });
        }
        if stop.load(Ordering::Relaxed) || opts.count.is_some_and(|n| summary.samples >= n) {
            break;
        }
        let elapsed = bus.now().saturating_duration_since(started);
        if let Some(wait) = opts.interval.checked_sub(elapsed).filter(|d| !d.is_zero()) {
            sleep(wait);
        }
    }
    Ok(summary)
}
