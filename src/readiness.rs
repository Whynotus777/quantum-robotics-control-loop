//! The one-command readiness check for plugging in an ODrive: it listens to the bus for heartbeat and encoder feedback, runs commissioning's safe-stop drill, proves the watchdog trips when feedback freezes, measures this host's wake timing against the runner preflight thresholds, and prints PASS/FAIL per item plus the hardware facts nobody has told it yet as UNKNOWN, or the same checklist as control.readiness/1 JSON with a ready/not_ready/fail status.

use std::fmt::Write as _;
use std::time::{Duration, Instant};

use crate::can::layout::{Layout, Vendor};
use crate::can::odrive::{
    axis_error_names, decode_error, decode_heartbeat, encode_estimates, encode_get_error_request,
    AxisState,
};
use crate::can::FrameBus;
use crate::clock::{Clock, SystemClock};
use crate::commission::{run, Options, Site, Status};
use crate::safety::{EstopReason, SafetyAction, SafetyConfig, Watchdog};
use crate::stats::StatsSummary;

/// Share of idle 1 kHz wakes more than 10 us late a host may show, and the worst single wake (us): the runner preflight's thresholds (examples/runner_probe.rs), measured on 13 hosted runners.
pub const LATE_SHARE_CUTOFF: f64 = 0.01;
pub const WAKE_CUTOFF_US: f64 = 1000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Pass,
    Fail,
    /// Not proved either way: not run, or a hardware fact nobody has supplied.
    Unknown,
}

pub struct Row {
    pub item: &'static str,
    pub verdict: Verdict,
    pub detail: String,
}

/// What the check may do and expect. The three hardware questions are None until someone sets them; the check never relies on a guessed answer.
pub struct Config {
    /// How long the bus is listened to for heartbeat and feedback.
    pub observe: Duration,
    /// Lowest acceptable encoder feedback rate per axis (Hz) and the longest acceptable silence between two frames.
    pub min_feedback_hz: f64,
    pub max_feedback_gap: Duration,
    /// The longest acceptable silence between two heartbeats (the ODrive default period is 100 ms).
    pub max_heartbeat_gap: Duration,
    /// How long a node has to answer a Get_Error request.
    pub reply_within: Duration,
    /// Send Get_Error as a remote frame, which is what the ODrive CAN docs specify (https://docs.odriverobotics.com/v/latest/manual/can-protocol.html: "the master sends a message with the RTR bit set"); false sends the empty data frame the docs call "susceptible to collisions with the ODrive's response". Neither has been seen answered by a real drive.
    pub get_error_rtr: bool,
    /// The loop's sensor timeout the watchdog item is proved against.
    pub sensor_timeout: Duration,
    /// Loop rate of the watchdog and timing items.
    pub hz: f64,
    /// Run commissioning's jog and safe-stop drill, which moves the axes; without it that item is UNKNOWN.
    pub allow_motion: bool,
    pub odrive_model: Option<String>,
    pub estop_cuts_dc: Option<bool>,
    pub encoder_index_wired: Option<bool>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            observe: Duration::from_secs(1),
            min_feedback_hz: 20.0,
            max_feedback_gap: Duration::from_millis(50),
            max_heartbeat_gap: Duration::from_millis(250),
            reply_within: Duration::from_millis(300),
            get_error_rtr: true,
            sensor_timeout: SafetyConfig::default().sensor_timeout,
            hz: 1000.0,
            allow_motion: false,
            odrive_model: None,
            estop_cuts_dc: None,
            encoder_index_wired: None,
        }
    }
}

/// What the bus showed for one axis during the listen.
#[derive(Default)]
struct Axis {
    heartbeats: u32,
    state: Option<u8>,
    error: u32,
    feedback: Vec<Instant>,
    /// When any frame of this node last arrived (heartbeat or feedback).
    last_any: Option<Instant>,
    last_heartbeat: Option<Instant>,
}

/// The decoded Axis_Error word: "none", or the names of its set bits and any unnamed remainder.
fn describe_error(error: u32) -> String {
    let (names, rest) = axis_error_names(error);
    match (names.is_empty(), rest) {
        (true, 0) => "none".to_string(),
        (_, 0) => format!("{error:#x} = {}", names.join(" | ")),
        _ => format!(
            "{error:#x} = {} (unnamed bits {rest:#x})",
            names.join(" | ")
        ),
    }
}

/// Every check, in order. 'allow_motion' off leaves the safe-stop item UNKNOWN; the layout's non-ODrive joints are ignored.
pub fn check<S: Site>(
    site: &S,
    layout: &Layout,
    cfg: &Config,
    opts: &Options,
    interface: &str,
) -> Vec<Row> {
    let nodes: Vec<u8> = layout
        .joints
        .iter()
        .filter(|j| j.vendor == Vendor::Odrive)
        .map(|j| j.id)
        .collect();
    let mut axes: Vec<Axis> = nodes.iter().map(|_| Axis::default()).collect();
    // The probe runs first, while nothing of this check is listening or moving, so its verdict is the host's and not the check's own load.
    let timing = timing_row();
    let mut rows = Vec::new();
    let heard_until = Instant::now() + cfg.observe;
    let listened = match site.rx() {
        Ok(mut rx) => {
            let end = heard_until;
            while Instant::now() < end {
                let Ok(Some((f, at))) = rx.recv_stamped(Duration::from_millis(5)) else {
                    continue;
                };
                for (a, &n) in axes.iter_mut().zip(&nodes) {
                    if let Some((node, error, state)) = decode_heartbeat(&f).filter(|h| h.0 == n) {
                        let _ = node;
                        (a.heartbeats, a.state, a.error) = (a.heartbeats + 1, Some(state), error);
                        (a.last_any, a.last_heartbeat) = (Some(at), Some(at));
                    } else if f.id == encode_estimates(n, 0.0, 0.0).id {
                        a.feedback.push(at);
                        a.last_any = Some(at);
                    }
                }
            }
            Ok(())
        }
        Err(e) => Err(e),
    };
    rows.push(match listened {
        Err(e) => Row {
            item: "heartbeat and axis state",
            verdict: Verdict::Fail,
            detail: format!("cannot listen: {e}"),
        },
        Ok(()) if nodes.is_empty() => Row {
            item: "heartbeat and axis state",
            verdict: Verdict::Fail,
            detail: "the layout has no ODrive joint".into(),
        },
        Ok(()) => heartbeat_row(&nodes, &axes),
    });
    rows.push(error_row(site, &nodes, cfg));
    rows.push(feedback_row(&nodes, &axes, cfg, heard_until));
    rows.push(silence_row(&nodes, &axes, cfg, heard_until));
    rows.push(safe_stop_row(site, layout, cfg, opts, interface));
    rows.push(watchdog_row(&axes, cfg, heard_until));
    rows.push(timing);
    rows.extend(unknowns(cfg));
    rows
}

fn heartbeat_row(nodes: &[u8], axes: &[Axis]) -> Row {
    let mut detail = String::new();
    let mut ok = true;
    for (a, n) in axes.iter().zip(nodes) {
        let healthy = a.heartbeats > 0
            && a.error == 0
            && matches!(a.state, Some(s) if s == AxisState::Idle as u8 || s == AxisState::ClosedLoopControl as u8);
        ok &= healthy;
        let _ = write!(
            detail,
            "node {n}: {} heartbeats, state {:?}, error {}{}; ",
            a.heartbeats,
            a.state,
            describe_error(a.error),
            if healthy { "" } else { " (not healthy)" }
        );
    }
    Row {
        item: "heartbeat and axis state",
        verdict: if ok { Verdict::Pass } else { Verdict::Fail },
        detail,
    }
}

fn feedback_row(nodes: &[u8], axes: &[Axis], cfg: &Config, heard_until: Instant) -> Row {
    let mut detail = String::new();
    let mut ok = true;
    for (a, n) in axes.iter().zip(nodes) {
        let hz = a.feedback.len() as f64 / cfg.observe.as_secs_f64();
        let gap = a
            .feedback
            .windows(2)
            .map(|w| w[1] - w[0])
            .max()
            .unwrap_or(Duration::MAX);
        let age = a
            .feedback
            .last()
            .map_or(Duration::MAX, |t| heard_until.saturating_duration_since(*t));
        let healthy =
            hz >= cfg.min_feedback_hz && gap <= cfg.max_feedback_gap && age <= cfg.max_feedback_gap;
        ok &= healthy;
        let shown = |d: Duration| {
            if d == Duration::MAX {
                "no frames".to_string()
            } else {
                format!("{d:?}")
            }
        };
        let _ = write!(
            detail,
            "node {n}: {hz:.0} Hz, longest gap {}, last frame {} ago{}; ",
            shown(gap),
            shown(age),
            if healthy {
                ""
            } else {
                " (below the floor or too quiet)"
            }
        );
    }
    Row {
        item: "encoder feedback rate and age",
        verdict: if ok { Verdict::Pass } else { Verdict::Fail },
        detail,
    }
}

/// The drive side going quiet, told apart from the software freeze: at the end of the listen every ODrive node must have sent a heartbeat and a feedback frame within the longest allowed gap. A node with neither is silent (drive, bus or power); one with heartbeats but no feedback has lost its encoder stream.
/// Asks every node for its Get_Error (Active_Errors and Disarm_Reason, the firmware 0.6.x fields: that family has no separate motor, encoder and controller words) and requires a reply with both clear; a node that does not answer fails the item. The request is a zero-length frame like the crate's Get_Version, and whether a real drive wants it as a remote frame is not settled.
fn error_row<S: Site>(site: &S, nodes: &[u8], cfg: &Config) -> Row {
    let item = "drive error fields (Get_Error)";
    let Ok((mut rx, mut tx)) = site.pair() else {
        return Row {
            item,
            verdict: Verdict::Fail,
            detail: "cannot open the bus to ask".into(),
        };
    };
    for &n in nodes {
        if tx
            .send(&encode_get_error_request(n, cfg.get_error_rtr))
            .is_err()
        {
            return Row {
                item,
                verdict: Verdict::Fail,
                detail: format!("could not send the request to node {n}"),
            };
        }
    }
    let mut replies = vec![None; nodes.len()];
    let end = Instant::now() + cfg.reply_within;
    while Instant::now() < end && replies.iter().any(Option::is_none) {
        if let Ok(Some(f)) = rx.recv(Duration::from_millis(5)) {
            if let Some((node, active, disarm)) = decode_error(&f) {
                if let Some(i) = nodes.iter().position(|&n| n == node) {
                    replies[i] = Some((active, disarm));
                }
            }
        }
    }
    let mut detail = String::new();
    let mut ok = true;
    for (n, r) in nodes.iter().zip(&replies) {
        match r {
            None => {
                ok = false;
                let _ = write!(detail, "node {n}: no reply within {:?}; ", cfg.reply_within);
            }
            Some((active, disarm)) => {
                ok &= *active == 0 && *disarm == 0;
                let _ = write!(
                    detail,
                    "node {n}: active errors {}, disarm reason {}; ",
                    describe_error(*active),
                    describe_error(*disarm)
                );
            }
        }
    }
    Row {
        item,
        verdict: if ok { Verdict::Pass } else { Verdict::Fail },
        detail,
    }
}

fn silence_row(nodes: &[u8], axes: &[Axis], cfg: &Config, heard_until: Instant) -> Row {
    let quiet =
        |t: Option<Instant>| t.map_or(Duration::MAX, |t| heard_until.saturating_duration_since(t));
    let mut detail = String::new();
    let mut ok = true;
    for (a, n) in axes.iter().zip(nodes) {
        let (any, beat, feed) = (
            quiet(a.last_any),
            quiet(a.last_heartbeat),
            quiet(a.feedback.last().copied()),
        );
        let problem = if any > cfg.max_feedback_gap {
            Some(format!(
                "the drive side is silent: no frame of any kind for {}",
                shown(any)
            ))
        } else if feed > cfg.max_feedback_gap {
            Some(format!(
                "heartbeats continue but feedback has been silent for {}",
                shown(feed)
            ))
        } else if beat > cfg.max_heartbeat_gap {
            Some(format!(
                "feedback continues but heartbeats have been silent for {}",
                shown(beat)
            ))
        } else {
            None
        };
        ok &= problem.is_none();
        let _ = write!(
            detail,
            "node {n}: {}; ",
            problem.unwrap_or_else(|| "sending".into())
        );
    }
    Row {
        item: "drive keeps sending (drive-side silence)",
        verdict: if ok { Verdict::Pass } else { Verdict::Fail },
        detail,
    }
}

fn shown(d: Duration) -> String {
    if d == Duration::MAX {
        "the whole listen".to_string()
    } else {
        format!("{d:?}")
    }
}

fn safe_stop_row<S: Site>(
    site: &S,
    layout: &Layout,
    cfg: &Config,
    opts: &Options,
    interface: &str,
) -> Row {
    let item = "safe stop within its decel limit";
    if !cfg.allow_motion {
        return Row {
            item,
            verdict: Verdict::Unknown,
            detail: "not run: it moves the axes; pass --yes to allow motion".into(),
        };
    }
    let report = run(
        site,
        layout,
        &Options {
            yes: true,
            ..opts.clone()
        },
        interface,
        &mut |_| true,
    );
    match report.stages.iter().find(|s| s.name == "safe_stop") {
        Some(s) => Row {
            item,
            verdict: if s.status == Status::Pass {
                Verdict::Pass
            } else {
                Verdict::Fail
            },
            detail: s.detail.clone(),
        },
        None => Row {
            item,
            verdict: Verdict::Fail,
            detail: "commissioning stopped before the safe-stop drill".into(),
        },
    }
}

/// The loop's watchdog against feedback that stops: live feedback is required first (a bus with none cannot prove anything), then the loop stops consuming it, as a frozen sensor would, and the watchdog must latch StaleSensor within its timeout plus two periods and command zero. The drive's own reaction to host silence is commissioning's job.
fn watchdog_row(axes: &[Axis], cfg: &Config, heard_until: Instant) -> Row {
    let item = "watchdog trips when feedback stops";
    let Some(last) = axes.iter().filter_map(|a| a.feedback.last()).max() else {
        return Row {
            item,
            verdict: Verdict::Fail,
            detail: "no feedback was heard, so there is no live feedback to freeze".into(),
        };
    };
    let quiet = heard_until.saturating_duration_since(*last);
    if quiet > cfg.max_feedback_gap {
        return Row {
            item,
            verdict: Verdict::Fail,
            detail: format!("feedback had already stopped {quiet:?} before the listen ended"),
        };
    }
    let mut dog = Watchdog::<1>::new(SafetyConfig {
        sensor_timeout: cfg.sensor_timeout,
        ..SafetyConfig::default()
    });
    let (clock, period) = (
        SystemClock::default(),
        Duration::from_secs_f64(1.0 / cfg.hz),
    );
    let (frozen, mut next) = (clock.now(), clock.now());
    let limit = cfg.sensor_timeout + 2 * period;
    loop {
        let age = frozen.elapsed();
        if let SafetyAction::Estop(reason) = dog.check_sensor(age) {
            let mut command = [1.0];
            dog.filter(&mut command);
            let ok = reason == EstopReason::StaleSensor && age <= limit && command == [0.0];
            return Row { item, verdict: if ok { Verdict::Pass } else { Verdict::Fail }, detail: format!("tripped {reason:?} after {age:?} of frozen feedback (limit {limit:?}), command {command:?}") };
        }
        if age > limit {
            return Row {
                item,
                verdict: Verdict::Fail,
                detail: format!("still running after {age:?} of frozen feedback (limit {limit:?})"),
            };
        }
        next += period;
        clock.sleep_until(next, Duration::ZERO);
    }
}

/// Whether a probe summary is within the preflight thresholds, and the line that says so: the share of wakes over 10 us late and the worst wake (the loop's release lateness or a ppoll that woke late).
pub fn timing_verdict(s: &StatsSummary) -> (bool, String) {
    let late: u64 = s.lateness[1..].iter().sum();
    let share = late as f64 / s.cycles.max(1) as f64;
    let ok = s.cycles > 0 && share <= LATE_SHARE_CUTOFF && s.wake_max_all_us <= WAKE_CUTOFF_US;
    let rt = if crate::rt::enter_once().fifo.is_ok() {
        "granted"
    } else {
        "not granted: a plain timer wakes late by design"
    };
    (ok, format!("{late} of {} idle 1 kHz wakes over 10 us late ({:.2}% against {:.0}%), worst wake {:.0} us (limit {WAKE_CUTOFF_US:.0} us); SCHED_FIFO {rt}", s.cycles, share * 100.0, LATE_SHARE_CUTOFF * 100.0, s.wake_max_all_us))
}

/// This host's wake timing through the runner preflight's own probe, against its thresholds.
pub fn timing_row() -> Row {
    let (ok, detail) = timing_verdict(&crate::hostload::idle_wake_probe(Duration::from_secs(1)));
    Row {
        item: "loop timing against the preflight thresholds",
        verdict: if ok { Verdict::Pass } else { Verdict::Fail },
        detail: format!("{detail}; {}", what_else_runs()),
    }
}

/// What else was running when the probe did: the other threads of this process and the 1-minute load average (everything else on the host).
fn what_else_runs() -> String {
    let threads = std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines()
                .find_map(|l| l.strip_prefix("Threads:")?.trim().parse::<u32>().ok())
        });
    let load = std::fs::read_to_string("/proc/loadavg")
        .ok()
        .and_then(|s| s.split_whitespace().next().map(str::to_string));
    format!(
        "probe ran before the listen and any motion; other threads in this process: {}, load average {}",
        threads.map_or("unknown".to_string(), |n| n.saturating_sub(1).to_string()),
        load.as_deref().unwrap_or("unknown")
    )
}

/// The open hardware questions: UNKNOWN until set, with the safe assumption the check makes meanwhile.
fn unknowns(cfg: &Config) -> Vec<Row> {
    let fact = |item, set: Option<String>, assumed: &str| Row {
        item,
        verdict: Verdict::Unknown,
        detail: set.map_or_else(
            || format!("not set; assumed for safety: {assumed}"),
            |v| format!("set to {v}, not verified by this check"),
        ),
    };
    vec![
        fact(
            "ODrive model",
            cfg.odrive_model.clone(),
            "nothing model-specific is relied on",
        ),
        fact(
            "e-stop cuts DC power",
            cfg.estop_cuts_dc.map(|v| v.to_string()),
            "it does not: the check relies only on the commanded stop",
        ),
        fact(
            "encoder index wired",
            cfg.encoder_index_wired.map(|v| v.to_string()),
            "it is not: no index search or homing is relied on",
        ),
    ]
}

/// What a run would do, as text, with no socket opened and nothing sent: the ids to look for in candump per ODrive node, what each step transmits, whether anything moves, and the facts still UNKNOWN. An operator checks the layout against the wiring with it before the first frame.
pub fn plan(layout: &Layout, cfg: &Config, interface: &str) -> String {
    let mut out =
        format!("readiness plan for {interface} (dry run: no socket opened, nothing sent)\n");
    for j in layout.joints.iter().filter(|j| j.vendor == Vendor::Odrive) {
        let _ =
            writeln!(
            out,
            "node {}: heartbeat {:#05x}, encoder feedback {:#05x}, Get_Error request {:#05x} ({})",
            j.id,
            (u32::from(j.id) << 5) | 0x01, // node_id << 5 | Heartbeat (CANSimple cmd 0x01)
            encode_estimates(j.id, 0.0, 0.0).id,
            encode_get_error_request(j.id, cfg.get_error_rtr).id & 0x7FF,
            if cfg.get_error_rtr { "remote frame" } else { "data frame" }
        );
    }
    let _ = writeln!(out, "candump -L {interface} should show every heartbeat id above about every 100 ms before the check is run; a missing id is a wrong node id, baud rate or wiring.");
    let _ = writeln!(
        out,
        "listens {:?}, then sends one Get_Error request per node.",
        cfg.observe
    );
    let _ = writeln!(
        out,
        "{}",
        if cfg.allow_motion {
            "--yes given: the safe-stop drill commands torque and the axes MOVE; keep the e-stop in reach."
        } else {
            "no --yes: nothing moves, and the safe-stop item will read UNKNOWN."
        }
    );
    for row in unknowns(cfg) {
        let _ = writeln!(out, "UNKNOWN {}: {}", row.item, row.detail);
    }
    out
}

/// The items check() proves (the rest are the UNKNOWN hardware facts).
const PROVED: usize = 7;

/// True when the proved items all passed.
pub fn safe_to_run(rows: &[Row]) -> bool {
    rows.iter().take(PROVED).all(|r| r.verdict == Verdict::Pass)
}

/// One line per item, 'PASS', 'FAIL' or 'UNKNOWN' first, then the verdict on the whole.
pub fn render(rows: &[Row]) -> String {
    let mut out = String::new();
    for r in rows {
        let tag = match r.verdict {
            Verdict::Pass => "PASS   ",
            Verdict::Fail => "FAIL   ",
            Verdict::Unknown => "UNKNOWN",
        };
        let _ = writeln!(out, "{tag} {}: {}", r.item, r.detail);
    }
    let _ = writeln!(
        out,
        "{}",
        if safe_to_run(rows) {
            "READY: every proved item passed (nothing here is a hardware result unless run on a real bus)"
        } else {
            "NOT READY: at least one item did not pass"
        }
    );
    out
}

/// The checklist as one machine-readable JSON object (schema control.readiness/1): whether it is safe to run and every item's verdict and detail.
/// 'ready' when every proved item passed, 'fail' when a proved item failed, else 'not_ready' (a proved item is UNKNOWN, as the safe-stop drill is without --yes).
pub fn status(rows: &[Row]) -> &'static str {
    if safe_to_run(rows) {
        "ready"
    } else if rows.iter().take(PROVED).any(|r| r.verdict == Verdict::Fail) {
        "fail"
    } else {
        "not_ready"
    }
}

/// The checklist as one machine-readable JSON object (schema control.readiness/1): status ('ready', 'not_ready' or 'fail'), verdict counts, every check as name/status/detail, and the older safe_to_run and items fields.
pub fn render_json(rows: &[Row]) -> String {
    use crate::report::json_str;
    let verdict = |v: Verdict| match v {
        Verdict::Pass => "pass",
        Verdict::Fail => "fail",
        Verdict::Unknown => "unknown",
    };
    let count = |v: Verdict| rows.iter().filter(|r| r.verdict == v).count();
    let checks: Vec<String> = rows
        .iter()
        .map(|r| {
            format!(
                r#"{{"name":{},"status":"{}","detail":{}}}"#,
                json_str(r.item),
                verdict(r.verdict),
                json_str(&r.detail)
            )
        })
        .collect();
    let items: Vec<String> = rows
        .iter()
        .map(|r| {
            format!(
                r#"{{"item":{},"verdict":"{}","detail":{}}}"#,
                json_str(r.item),
                verdict(r.verdict),
                json_str(&r.detail)
            )
        })
        .collect();
    format!(
        r#"{{"schema":"control.readiness/1","status":"{}","summary":{{"pass":{},"fail":{},"unknown":{}}},"checks":[{}],"safe_to_run":{},"items":[{}]}}"#,
        status(rows),
        count(Verdict::Pass),
        count(Verdict::Fail),
        count(Verdict::Unknown),
        checks.join(","),
        safe_to_run(rows),
        items.join(",")
    )
}
