//! Schema-versioned JSON-lines event log (`control.events/1`): fixed-size records the control thread hands to a bounded queue without waiting, written by a logger thread, so observability never blocks or allocates on the loop.

use std::io::Write;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::Arc;
use std::thread::JoinHandle;

/// Schema id of every line; readers must reject another major. Fields are only ever added within a major.
pub const SCHEMA: &str = "control.events/1";

/// What trips the coordinated safe stop (see [crate::supervisor]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger {
    CommLoss,
    QuickStop,
    Jam,
    HardStop,
    Emergency,
    /// An operator-initiated stop (the commissioning drill).
    Operator,
    /// A joint strayed past its tracking-error limit while following a trajectory.
    Tracking,
}

impl Trigger {
    pub const ALL: [Trigger; 7] = [
        Self::CommLoss,
        Self::QuickStop,
        Self::Jam,
        Self::HardStop,
        Self::Emergency,
        Self::Operator,
        Self::Tracking,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::CommLoss => "comm_loss",
            Self::QuickStop => "quick_stop",
            Self::Jam => "jam",
            Self::HardStop => "hard_stop",
            Self::Emergency => "emergency",
            Self::Operator => "operator",
            Self::Tracking => "tracking",
        }
    }
}

/// What happened. `state` is the drive state after the event where one is known.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Event {
    /// Feedback or heartbeats from joint stopped arriving (or its read failed).
    CommLoss,
    /// The drive reports Quick stop active.
    QuickStop,
    /// The joint is commanded but does not move while drawing torque: a seized mechanism.
    Jam,
    /// The joint stopped moving against a mechanical end while still being driven.
    HardStop,
    /// A CANopen emergency frame; `code` is its error code.
    Emergency { code: u16 },
    /// The drive's state word changed.
    StateChange { from: u16, to: u16 },
    /// A periodic sample of one joint.
    Telemetry,
    /// The coordinated safe stop engaged because of 'trigger' on this record's joint, or (stopped) has brought every joint to rest.
    Supervisor { trigger: Trigger, stopped: bool },
    /// A periodic sample of how far one joint is from its trajectory reference (rad, reference minus measured).
    Tracking { error_rad: f64 },
    /// A joint's tracking error passed its limit: a safe-stop trigger.
    TrackingBreach { error_rad: f64 },
    /// The operator asked for a reset; 'accepted' says whether it was granted (every fault cleared and every joint reporting).
    Reset { accepted: bool },
}

impl Event {
    /// The safe-stop trigger this event is, if it is one.
    pub fn trigger(&self) -> Option<Trigger> {
        match self {
            Self::CommLoss => Some(Trigger::CommLoss),
            Self::QuickStop => Some(Trigger::QuickStop),
            Self::Jam => Some(Trigger::Jam),
            Self::HardStop => Some(Trigger::HardStop),
            Self::Emergency { .. } => Some(Trigger::Emergency),
            Self::TrackingBreach { .. } => Some(Trigger::Tracking),
            _ => None,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Self::CommLoss => "comm_loss",
            Self::QuickStop => "quick_stop",
            Self::Jam => "jam",
            Self::HardStop => "hard_stop",
            Self::Emergency { .. } => "emergency",
            Self::StateChange { .. } => "state_change",
            Self::Telemetry => "telemetry",
            Self::Supervisor { .. } => "supervisor",
            Self::Reset { .. } => "reset",
            Self::Tracking { .. } => "tracking",
            Self::TrackingBreach { .. } => "tracking_breach",
        }
    }
}

/// One log record; `Copy` and allocation-free so the control thread can build it in place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Record {
    pub cycle: u64,
    /// Nanoseconds since the start of the run.
    pub t_ns: u64,
    /// Joint index, or `u8::MAX` for a record about the whole loop.
    pub joint: u8,
    pub event: Event,
    pub position_rad: f64,
    pub velocity_rad_s: f64,
    pub torque_nm: f64,
    pub state: u16,
}

fn num(v: f64) -> String {
    if v.is_finite() {
        format!("{v:.6}")
    } else {
        "null".into()
    }
}

impl Record {
    /// One `control.events/1` line (no trailing newline); a non-finite measurement is written as null.
    pub fn to_jsonl(&self) -> String {
        let extra = match self.event {
            Event::Emergency { code } => format!(r#","code":{code}"#),
            Event::StateChange { from, to } => format!(r#","from":{from},"to":{to}"#),
            Event::Reset { accepted } => format!(r#","accepted":{accepted}"#),
            Event::Tracking { error_rad } | Event::TrackingBreach { error_rad } => {
                format!(r#","error_rad":{}"#, num(error_rad))
            }
            Event::Supervisor { trigger, stopped } => format!(
                r#","trigger":"{}","phase":"{}""#,
                trigger.name(),
                if stopped { "stopped" } else { "engaged" }
            ),
            _ => String::new(),
        };
        format!(
            r#"{{"schema":"{}","event":"{}","cycle":{},"t_ns":{},"joint":{},"position_rad":{},"velocity_rad_s":{},"torque_nm":{},"state":{}{}}}"#,
            SCHEMA,
            self.event.name(),
            self.cycle,
            self.t_ns,
            self.joint,
            num(self.position_rad),
            num(self.velocity_rad_s),
            num(self.torque_nm),
            self.state,
            extra
        )
    }
}

/// The control thread's end: `emit` never waits and never allocates; a full queue drops the record and counts it.
#[derive(Clone)]
pub struct EventSink {
    tx: SyncSender<Record>,
    dropped: Arc<AtomicU64>,
}

impl EventSink {
    pub fn emit(&self, record: Record) {
        if let Err(TrySendError::Full(_) | TrySendError::Disconnected(_)) = self.tx.try_send(record)
        {
            self.dropped.fetch_add(1, Relaxed);
        }
    }

    pub fn dropped(&self) -> u64 {
        self.dropped.load(Relaxed)
    }
}

/// What the logger thread wrote.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LogSummary {
    pub written: u64,
    /// Records the queue refused because the writer fell behind.
    pub dropped: u64,
}

/// Starts the logger thread that writes every record as one JSON line to `out`. The queue holds `capacity` records.
pub fn spawn_logger(
    out: impl Write + Send + 'static,
    capacity: usize,
) -> (EventSink, JoinHandle<LogSummary>) {
    let (tx, rx): (SyncSender<Record>, Receiver<Record>) = sync_channel(capacity.max(1));
    let dropped = Arc::new(AtomicU64::new(0));
    let sink = EventSink {
        tx,
        dropped: dropped.clone(),
    };
    let handle = std::thread::Builder::new()
        .name("event-log".into())
        .spawn(move || {
            let mut out = std::io::BufWriter::new(out);
            let mut written = 0;
            while let Ok(record) = rx.recv() {
                let _ = writeln!(out, "{}", record.to_jsonl());
                written += 1;
            }
            let dropped = dropped.load(Relaxed);
            if dropped > 0 {
                let _ = writeln!(
                    out,
                    r#"{{"schema":"{SCHEMA}","event":"dropped","count":{dropped}}}"#
                );
            }
            let _ = out.flush();
            LogSummary { written, dropped }
        })
        .expect("spawn event log thread");
    (sink, handle)
}
