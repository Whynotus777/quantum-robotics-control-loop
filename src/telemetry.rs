//! Non-blocking telemetry hand-off to a tokio consumer thread, so observability can never stall the control thread (samples are dropped instead).

use tokio::sync::mpsc;

/// One cycle of joint 0. Units are in the field names: radians, newton-metres, nanoseconds.
#[derive(Debug, Clone, Copy)]
pub struct TelemetrySample {
    pub cycle: u64,
    pub jitter_ns: u64,
    pub position_rad: f64,
    pub command_nm: f64,
    pub estop: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TelemetrySummary {
    pub received: u64,
    pub max_jitter_us: f64,
    pub estop_seen: bool,
}

/// Start a tokio runtime on its own thread and consume telemetry samples.
pub fn spawn_collector() -> (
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
                    s.estop_seen |= sample.estop;
                }
                s
            })
        })
        .expect("spawn telemetry thread");
    (tx, handle)
}
