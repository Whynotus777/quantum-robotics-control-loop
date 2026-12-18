//! One read-only, schema-versioned (control.bus_diag/1) health snapshot of every joint on a layout bus, whatever its vendor: ODrive probes reused from odrive_diag, CiA 402 statusword and error code read by SDO, RMD status 1 asked for, AK, AK servo and generic drives heard passively, each joint rated ok, warn, fault or no_response.

use std::fmt::Write as _;
use std::io::Write as IoWrite;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use super::cia402::{decode_sdo_reply, sdo_upload_request, tripped, SdoReply};
use super::layout::{Joint, Layout, Vendor};
use super::odrive::RTR;
use super::odrive_diag::{self, DiagConfig, NodeDiag, Thresholds};
use super::scan::vendor_name;
use super::{Frame, FrameBus};
use crate::traits::IoError;

pub const SCHEMA: &str = "control.bus_diag/1";
/// ODrive.Error bit ESTOP_REQUESTED: latched by an e-stop until cleared, so on its own it warns rather than faults.
const ESTOP_REQUESTED: u32 = 0x0200_0000;

/// How a joint is: answered and healthy, answered but not enabled or with only an e-stop latched, reporting a fault, or silent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    Ok,
    Warn,
    Fault,
    NoResponse,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Status::Ok => "ok",
            Status::Warn => "warn",
            Status::Fault => "fault",
            Status::NoResponse => "no_response",
        }
    }
}

/// What one joint reported during the window, with the findings that set its status.
#[derive(Debug, Clone)]
pub struct JointDiag {
    pub joint: usize,
    pub vendor: Vendor,
    pub id: u8,
    pub bus: usize,
    pub status: Status,
    pub state: Option<String>,
    pub error: Option<u32>,
    pub temp_c: Option<f32>,
    pub voltage_v: Option<f32>,
    pub findings: Vec<String>,
    seen: bool,
    warn: bool,
}

/// The joints of one layout bus and the window and ODrive thresholds to judge them with.
#[derive(Debug, Clone)]
pub struct BusConfig {
    pub bus: usize,
    pub joints: Vec<(usize, Joint)>,
    pub window: Duration,
    pub thresholds: Thresholds,
    /// Applied to every vendor that reports a temperature, unlike the ODrive-only FET and motor limits.
    pub max_temp_c: Option<f32>,
}

impl BusConfig {
    /// The joints of `layout` on bus `bus`, with their layout indices.
    pub fn from_layout(
        layout: &Layout,
        bus: usize,
        window: Duration,
        thresholds: Thresholds,
    ) -> Self {
        let joints = layout
            .joints
            .iter()
            .enumerate()
            .filter(|(_, j)| j.bus == bus)
            .map(|(i, j)| (i, *j))
            .collect();
        Self {
            bus,
            joints,
            window,
            thresholds,
            max_temp_c: None,
        }
    }
}

/// One snapshot of a bus.
#[derive(Debug, Clone)]
pub struct BusReport {
    pub interface: String,
    pub bus: usize,
    pub window_ms: u64,
    pub frames: u64,
    pub joints: Vec<JointDiag>,
}

impl BusReport {
    /// Healthy when there is at least one joint and none is faulted or silent.
    pub fn healthy(&self) -> bool {
        !self.joints.is_empty()
            && self
                .joints
                .iter()
                .all(|j| matches!(j.status, Status::Ok | Status::Warn))
    }
}

fn query(id: u32, data: &[u8]) -> Frame {
    let mut d = [0; 8];
    d[..data.len()].copy_from_slice(data);
    Frame {
        id,
        len: data.len() as u8,
        data: d,
        extended: false,
    }
}

/// The read queries a snapshot sends: ODrive version, error, bus voltage and temperature; CiA 402 statusword 0x6041 and error code 0x603F; RMD status 1. AK, AK servo and generic drives are only listened to, since asking them means sending a command.
pub fn queries(cfg: &BusConfig) -> Vec<Frame> {
    let mut out = Vec::new();
    for (_, j) in &cfg.joints {
        let id = u32::from(j.id);
        match j.vendor {
            Vendor::Odrive => out.extend(
                [0x00, 0x03 | RTR, 0x17 | RTR, 0x15 | RTR].map(|c| query((id << 5) | c, &[])),
            ),
            Vendor::Cia402 => {
                out.push(sdo_upload_request(j.id, 0x6041, 0));
                out.push(sdo_upload_request(j.id, 0x603F, 0));
            }
            Vendor::Rmd => out.push(query(0x140 + id, &[0x9A])),
            _ => {}
        }
    }
    out
}

/// The name of a CiA 402 power state from its statusword.
fn cia402_state(sw: u16) -> &'static str {
    if tripped(sw) {
        return if sw & 0x6F == 0x07 {
            "quick stop active"
        } else {
            "fault"
        };
    }
    match (sw & 0x4F, sw & 0x6F) {
        (0x40, _) => "switch on disabled",
        (_, 0x21) => "ready to switch on",
        (_, 0x23) => "switched on",
        (_, 0x27) => "operation enabled",
        _ => "unknown",
    }
}

impl JointDiag {
    fn new(joint: usize, j: &Joint) -> Self {
        Self {
            joint,
            vendor: j.vendor,
            id: j.id,
            bus: j.bus,
            status: Status::NoResponse,
            state: None,
            error: None,
            temp_c: None,
            voltage_v: None,
            findings: Vec::new(),
            seen: false,
            warn: false,
        }
    }

    fn fault(&mut self, why: String) {
        if !self.findings.contains(&why) {
            self.findings.push(why);
        }
        self.status = Status::Fault;
    }

    fn cia402_statusword(&mut self, sw: u16) {
        self.seen = true;
        self.state = Some(cia402_state(sw).to_string());
        if tripped(sw) {
            self.fault(format!("statusword {sw:#06x} ({})", cia402_state(sw)));
        }
    }

    /// Reads a frame if it belongs to this non-ODrive joint.
    fn observe(&mut self, f: &Frame) {
        let d = &f.data;
        let id = u32::from(self.id);
        let std8 = !f.extended && f.len == 8;
        match self.vendor {
            Vendor::Cia402 => {
                let own = |base: u32| !f.extended && f.id == base + id;
                if let Some((_, index, 0, SdoReply::Value(v))) =
                    decode_sdo_reply(f).filter(|r| r.0 == self.id)
                {
                    match index {
                        0x6041 => self.cia402_statusword(v as u16),
                        0x603F => {
                            self.seen = true;
                            self.error = Some(v);
                        }
                        _ => {}
                    }
                } else if own(0x180) && f.len == 8 {
                    self.cia402_statusword(u16::from_le_bytes([d[0], d[1]]));
                } else if own(0x080) && f.len >= 2 {
                    self.seen = true;
                    self.fault(format!(
                        "emergency 0x{:04x}",
                        u16::from_le_bytes([d[0], d[1]])
                    ));
                } else if own(0x700) && f.len >= 1 {
                    self.seen = true;
                }
            }
            Vendor::Rmd if std8 && f.id == 0x240 + id => {
                if d[0] == 0x9A {
                    self.seen = true;
                    self.temp_c = Some(f32::from(d[1] as i8));
                    let flags = u16::from_le_bytes([d[6], d[7]]);
                    if flags != 0 {
                        self.error = Some(u32::from(flags));
                        self.fault(format!("error flags 0x{flags:04x}"));
                    }
                } else if [0x9C, 0xA1, 0xA2, 0xA4].contains(&d[0]) {
                    self.seen = true;
                }
            }
            Vendor::Ak if std8 && f.id == id && d[0] == self.id => {
                self.seen = true;
                self.temp_c = Some(f32::from(d[6]) - 40.0);
                if d[7] != 0 {
                    self.error = Some(u32::from(d[7]));
                    self.fault(format!("error flag {}", d[7]));
                }
            }
            Vendor::AkServo
                if f.extended
                    && f.len == 8
                    && f.id & 0x1FFF_FF00 == 0x2900
                    && f.id & 0xFF == id =>
            {
                self.seen = true;
                self.temp_c = Some(f32::from(d[6] as i8));
                if d[7] != 0 {
                    self.error = Some(u32::from(d[7]));
                    self.fault(format!("error code {}", d[7]));
                }
            }
            Vendor::Generic
                if std8
                    && f.id >> 8 == 1
                    && (f.id >> 6) & 3 == 1
                    && (f.id & 63) as usize == self.joint =>
            {
                self.seen = true;
                if d[6] & 1 != 0 {
                    self.fault("fault status bit".into());
                }
            }
            _ => {}
        }
    }

    fn absorb_odrive(&mut self, n: &NodeDiag) {
        self.seen = n.heartbeat_state.is_some() || n.version.is_some() || n.bus_voltage_v.is_some();
        self.state = n.heartbeat_state.map(|s| s.to_string());
        self.temp_c = n.fet_temp_c;
        self.voltage_v = n.bus_voltage_v;
        let words = [n.heartbeat_error, n.active_errors, n.disarm_reason];
        self.error = words.iter().flatten().copied().find(|&w| w != 0);
        for f in &n.faults {
            let error_word = ["heartbeat_error", "active_errors", "disarm_reason"]
                .iter()
                .any(|k| f.starts_with(k));
            if error_word && words.iter().flatten().all(|w| w & !ESTOP_REQUESTED == 0) {
                self.warn = true;
                if !self.findings.iter().any(|x| x == "ESTOP_REQUESTED latched") {
                    self.findings.push("ESTOP_REQUESTED latched".into());
                }
            } else if f == "no heartbeat received" && self.seen {
                // Answered a query but sent no heartbeat in the window: alive, just quiet.
                self.warn = true;
                self.findings.push(f.clone());
            } else {
                self.fault(f.clone());
            }
        }
    }

    /// Bus voltage and temperature limits, checked on whatever the joint reported.
    fn apply_limits(&mut self, t: &Thresholds, max_temp_c: Option<f32>) {
        if !self.seen {
            return;
        }
        let mut over = Vec::new();
        if let Some(v) = self.voltage_v {
            if let Some(min) = t.min_vbus_v.filter(|&m| v < m) {
                over.push(format!("vbus {v:.2} V below min {min:.2} V"));
            }
            if let Some(max) = t.max_vbus_v.filter(|&m| v > m) {
                over.push(format!("vbus {v:.2} V above max {max:.2} V"));
            }
        }
        if let (Some(temp), Some(max)) = (self.temp_c, max_temp_c) {
            if temp > max {
                over.push(format!("temp {temp:.1} C above max {max:.1} C"));
            }
        }
        for why in over {
            if !self.findings.contains(&why) {
                self.fault(why);
            }
        }
    }

    fn judge(&mut self) {
        if !self.seen {
            self.status = Status::NoResponse;
            self.findings.push("no response".into());
            return;
        }
        if self.status == Status::Fault {
            return;
        }
        if self.vendor == Vendor::Cia402 {
            match self.state.as_deref() {
                Some("operation enabled") => {}
                Some(s) => {
                    self.warn = true;
                    self.findings.push(format!("not enabled: {s}"));
                }
                None => {
                    self.warn = true;
                    self.findings.push("alive, no statusword read".into());
                }
            }
            if let Some(code) = self.error.filter(|&c| c != 0) {
                self.warn = true;
                self.findings.push(format!("error code 0x{code:04x}"));
            }
        }
        self.status = if self.warn { Status::Warn } else { Status::Ok };
    }
}

/// Passes a bus through and keeps every frame read, so one listen window serves the ODrive snapshot and the other vendors.
struct Tap<'a, B> {
    inner: &'a mut B,
    seen: Vec<Frame>,
}

impl<B: FrameBus> FrameBus for Tap<'_, B> {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        self.inner.send(frame)
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        let hit = self.inner.recv_stamped(timeout)?;
        if let Some((f, _)) = &hit {
            self.seen.push(*f);
        }
        Ok(hit)
    }
    fn now(&self) -> Instant {
        self.inner.now()
    }
}

/// Sends the read queries, listens for `cfg.window`, and rates every joint of the bus.
pub fn snapshot<B: FrameBus>(
    bus: &mut B,
    interface: &str,
    cfg: &BusConfig,
) -> Result<BusReport, IoError> {
    let odrive_nodes: Vec<u8> = cfg
        .joints
        .iter()
        .filter(|(_, j)| j.vendor == Vendor::Odrive)
        .map(|(_, j)| j.id)
        .collect();
    // odrive_diag sends the ODrive queries itself.
    for q in queries(cfg).iter().filter(|q| !is_odrive_query(q)) {
        bus.send(q)?;
    }
    let mut joints: Vec<JointDiag> = cfg
        .joints
        .iter()
        .map(|(i, j)| JointDiag::new(*i, j))
        .collect();
    let (frames, heard, odrive) = if odrive_nodes.is_empty() {
        let end = bus.now() + cfg.window;
        let mut heard = Vec::new();
        while let Some(left) = end
            .checked_duration_since(bus.now())
            .filter(|d| !d.is_zero())
        {
            let Some(f) = bus.recv(left)? else { break };
            heard.push(f);
        }
        (heard.len() as u64, heard, None)
    } else {
        let ocfg = DiagConfig {
            nodes: odrive_nodes,
            window: cfg.window,
            rtr: true,
            thresholds: cfg.thresholds,
        };
        let mut tap = Tap {
            inner: bus,
            seen: Vec::new(),
        };
        let report = odrive_diag::snapshot(&mut tap, interface, &ocfg)?;
        (report.frames, tap.seen, Some(report))
    };
    for f in &heard {
        for j in joints.iter_mut().filter(|j| j.vendor != Vendor::Odrive) {
            j.observe(f);
        }
    }
    for j in &mut joints {
        if j.vendor == Vendor::Odrive {
            if let Some(n) = odrive
                .as_ref()
                .and_then(|r| r.nodes.iter().find(|n| n.node == j.id))
            {
                j.absorb_odrive(n);
            }
        }
        j.judge();
        j.apply_limits(&cfg.thresholds, cfg.max_temp_c);
    }
    Ok(BusReport {
        interface: interface.to_string(),
        bus: cfg.bus,
        window_ms: cfg.window.as_millis() as u64,
        frames,
        joints,
    })
}

fn is_odrive_query(q: &Frame) -> bool {
    q.len == 0 && [0x00, 0x03, 0x15, 0x17].contains(&(q.id & !RTR & 0x1F))
}

fn json_str(s: &str) -> String {
    let mut out = String::from("\"");
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn num<T: std::fmt::Display>(v: Option<T>, prec: Option<usize>) -> String {
    match (v, prec) {
        (Some(x), Some(p)) => format!("{x:.p$}"),
        (Some(x), None) => format!("{x}"),
        (None, _) => "null".into(),
    }
}

/// Joint counts by status.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Summary {
    pub total: usize,
    pub ok: usize,
    pub warn: usize,
    pub fault: usize,
    pub no_response: usize,
}

impl BusReport {
    pub fn summary(&self) -> Summary {
        let mut s = Summary {
            total: self.joints.len(),
            ..Summary::default()
        };
        for j in &self.joints {
            match j.status {
                Status::Ok => s.ok += 1,
                Status::Warn => s.warn += 1,
                Status::Fault => s.fault += 1,
                Status::NoResponse => s.no_response += 1,
            }
        }
        s
    }
}

/// One line per joint: status, joint index, vendor, id, state, error, temperature, voltage and findings.
pub fn render(report: &BusReport) -> String {
    let mut out = format!(
        "bus {} on {}: {} frames in {} ms, {}\n",
        report.bus,
        report.interface,
        report.frames,
        report.window_ms,
        if report.healthy() {
            "healthy"
        } else {
            "NOT healthy"
        }
    );
    for j in &report.joints {
        let opt = |v: Option<String>| v.unwrap_or_else(|| "-".into());
        let _ = writeln!(
            out,
            "{:<11} joint {} {} id={} state={} error={} temp={} voltage={}{}",
            j.status.name(),
            j.joint,
            vendor_name(j.vendor),
            j.id,
            opt(j.state.clone()),
            opt(j.error.map(|e| format!("0x{e:x}"))),
            opt(j.temp_c.map(|t| format!("{t:.1}C"))),
            opt(j.voltage_v.map(|v| format!("{v:.2}V"))),
            if j.findings.is_empty() {
                String::new()
            } else {
                format!("  [{}]", j.findings.join("; "))
            }
        );
    }
    let s = report.summary();
    let _ = writeln!(
        out,
        "summary: total={} ok={} warn={} fault={} no_response={}",
        s.total, s.ok, s.warn, s.fault, s.no_response
    );
    out
}

/// The snapshot as one JSON object (schema control.bus_diag/1).
pub fn render_json(report: &BusReport) -> String {
    let joints: Vec<String> = report
        .joints
        .iter()
        .map(|j| {
            let findings: Vec<String> = j.findings.iter().map(|f| json_str(f)).collect();
            format!(
                r#"{{"joint":{},"vendor":"{}","id":{},"bus":{},"status":"{}","state":{},"error":{},"temp_c":{},"voltage_v":{},"findings":[{}]}}"#,
                j.joint,
                vendor_name(j.vendor),
                j.id,
                j.bus,
                j.status.name(),
                j.state.as_deref().map(json_str).unwrap_or_else(|| "null".into()),
                num(j.error, None),
                num(j.temp_c, Some(1)),
                num(j.voltage_v, Some(2)),
                findings.join(",")
            )
        })
        .collect();
    format!(
        r#"{{"schema":"{SCHEMA}","interface":{},"bus":{},"window_ms":{},"frames":{},"healthy":{},"summary":{{"total":{},"ok":{},"warn":{},"fault":{},"no_response":{}}},"joints":[{}]}}"#,
        json_str(&report.interface),
        report.bus,
        report.window_ms,
        report.frames,
        report.healthy(),
        report.summary().total,
        report.summary().ok,
        report.summary().warn,
        report.summary().fault,
        report.summary().no_response,
        joints.join(",")
    )
}

/// What a snapshot would send and listen for, without opening a socket.
pub fn plan(interface: &str, cfg: &BusConfig) -> String {
    let mut out = format!(
        "bus_diag plan for {interface} bus {} (dry run: no socket opened, nothing sent; window {} ms)\n",
        cfg.bus,
        cfg.window.as_millis()
    );
    for (i, j) in &cfg.joints {
        let how = match j.vendor {
            Vendor::Odrive => "query version, error, bus voltage, temperature; listen heartbeat",
            Vendor::Cia402 => "read statusword 0x6041 and error code 0x603F by SDO; listen TPDO1, emergency, heartbeat",
            Vendor::Rmd => "ask status 1 (0x9A): temperature and error flags",
            _ => "listen only (a query would be a command)",
        };
        let _ = writeln!(
            out,
            "joint {i} {} id={}: {how}",
            vendor_name(j.vendor),
            j.id
        );
    }
    out
}

/// Cadence and optional sample limit for `watch`.
#[derive(Debug, Clone, Copy)]
pub struct WatchOptions {
    pub interval: Duration,
    pub count: Option<u64>,
}

/// Outcome of a `--watch` stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WatchSummary {
    pub samples: u64,
    pub unhealthy: u64,
}

/// Streams one control.bus_diag/1 NDJSON line per snapshot, `interval` apart, until `count` samples or `stop`.
pub fn watch<B, W, F>(
    bus: &mut B,
    interface: &str,
    cfg: &BusConfig,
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
    let mut s = WatchSummary {
        samples: 0,
        unhealthy: 0,
    };
    while !stop.load(Ordering::Relaxed) && opts.count.is_none_or(|n| s.samples < n) {
        let started = bus.now();
        let report = snapshot(bus, interface, cfg)?;
        s.samples += 1;
        s.unhealthy += u64::from(!report.healthy());
        if writeln!(out, "{}", render_json(&report))
            .and_then(|()| out.flush())
            .is_err()
        {
            return Err(IoError {
                kind: "bus_diag output write failed",
            });
        }
        if let Some(wait) = opts
            .interval
            .checked_sub(bus.now().saturating_duration_since(started))
            .filter(|d| !d.is_zero())
        {
            sleep(wait);
        }
    }
    Ok(s)
}
