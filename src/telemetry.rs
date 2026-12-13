//! Non-blocking telemetry hand-off to a tokio consumer thread, so observability can never stall the control thread (samples are dropped instead), with one versioned JSON line per cycle in the report format.

use std::io::Write;

use tokio::sync::mpsc;

use crate::report::epoch_s;

/// Schema id of [`TelemetrySample::to_jsonl`]; readers must reject other majors. Fields are only ever added within a major.
pub const SCHEMA: &str = "control.cycle/1";

/// One cycle of joint 0. Units are in the field names: radians, newton-metres, nanoseconds.
#[derive(Debug, Clone, Copy)]
pub struct TelemetrySample {
    pub cycle: u64,
    pub jitter_ns: u64,
    /// From the cycle's release to its command being written.
    pub latency_ns: u64,
    /// Worst-case bits sent and received this cycle over the bus capacity of the cycle (0 when [`LoopConfig::bus_bps`] is unset); can exceed 1 only if the loop overruns.
    pub bus_load: f64,
    /// Cycles so far that got no new feedback (the sensor repeated its last sample).
    pub stale_feedback: u64,
    pub position_rad: f64,
    pub command_nm: f64,
    pub estop: bool,
}

impl TelemetrySample {
    /// One `control.cycle/1` line (no trailing newline).
    pub fn to_jsonl(&self) -> String {
        format!(
            concat!(
                r#"{{"schema":"{}","ts":{:.6},"component":"control_loop","event":"cycle","cycle":{},"jitter_ns":{},"#,
                r#""latency_ns":{},"bus_load":{:.6},"stale_feedback":{},"position_rad":{:.6},"command_nm":{:.6},"estop":{}}}"#
            ),
            SCHEMA,
            epoch_s(),
            self.cycle,
            self.jitter_ns,
            self.latency_ns,
            self.bus_load,
            self.stale_feedback,
            self.position_rad,
            self.command_nm,
            self.estop
        )
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TelemetrySummary {
    pub received: u64,
    pub max_jitter_us: f64,
    pub max_latency_us: f64,
    pub max_bus_load: f64,
    pub stale_feedback: u64,
    pub estop_seen: bool,
}

/// Start a tokio runtime on its own thread and consume telemetry samples.
pub fn spawn_collector() -> (
    mpsc::Sender<TelemetrySample>,
    std::thread::JoinHandle<TelemetrySummary>,
) {
    spawn(None)
}

/// [`spawn_collector`] that also writes every sample as a `control.cycle/1` line to `out` (a file, a pipe), flushed when the loop ends.
pub fn spawn_jsonl_collector(
    out: impl Write + Send + 'static,
) -> (
    mpsc::Sender<TelemetrySample>,
    std::thread::JoinHandle<TelemetrySummary>,
) {
    spawn(Some(Box::new(std::io::BufWriter::new(out))))
}

fn spawn(
    mut out: Option<Box<dyn Write + Send>>,
) -> (
    mpsc::Sender<TelemetrySample>,
    std::thread::JoinHandle<TelemetrySummary>,
) {
    let (tx, mut rx) = mpsc::channel::<TelemetrySample>(1024);
    let handle = std::thread::Builder::new()
        .name("telemetry".into())
        .spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
                .expect("tokio runtime");
            rt.block_on(async move {
                let mut s = TelemetrySummary::default();
                while let Some(sample) = rx.recv().await {
                    s.received += 1;
                    s.max_jitter_us = s.max_jitter_us.max(sample.jitter_ns as f64 / 1000.0);
                    s.max_latency_us = s.max_latency_us.max(sample.latency_ns as f64 / 1000.0);
                    s.max_bus_load = s.max_bus_load.max(sample.bus_load);
                    s.stale_feedback = sample.stale_feedback;
                    s.estop_seen |= sample.estop;
                    if let Some(out) = out.as_mut() {
                        let _ = writeln!(out, "{}", sample.to_jsonl());
                    }
                }
                if let Some(out) = out.as_mut() {
                    let _ = out.flush();
                }
                s
            })
        })
        .expect("spawn telemetry thread");
    (tx, handle)
}
