//! The bench bring-up sequence as one fail-closed run: bench check, commissioning, homing, the synchronised move, the safe stop, each timed and reported, with the first failure skipping every later stage so nothing moves after a check that did not pass, and one JSON report of the lot.

use std::time::Instant;

use crate::report::json_str;

/// The stages, in the order they run.
pub const STAGES: [&str; 5] = ["bench_check", "commission", "home", "move", "safe_stop"];

/// The order of a run that searches from the power-up position: homing before commissioning's drills have moved anything.
pub const STAGES_HOME_FIRST: [&str; 5] = ["bench_check", "home", "commission", "move", "safe_stop"];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Status {
    Pass,
    Fail,
    Skipped,
}

impl Status {
    fn name(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Fail => "fail",
            Self::Skipped => "skipped",
        }
    }
}

pub struct StageReport {
    pub name: &'static str,
    pub status: Status,
    pub detail: String,
    pub ms: f64,
    /// Commission stage only: each commissioned bus's jog-stage worst_wait_us (the longest worst-cycle ppoll wait of its jogs, us), so a failed bring-up can be read against the simulator's send gaps.
    pub jog_worst_wait_us: Option<Vec<u64>>,
}

/// A run in progress: stages are offered in order, and after one fails the rest are recorded as skipped without running.
pub struct Sequence {
    order: &'static [&'static str; 5],
    stages: Vec<StageReport>,
    stop_reason: Option<String>,
}

impl Default for Sequence {
    fn default() -> Self {
        Self::new()
    }
}

impl Sequence {
    pub fn new() -> Self {
        Self {
            order: &STAGES,
            stages: Vec::new(),
            stop_reason: None,
        }
    }

    /// A run that homes before commissioning ([STAGES_HOME_FIRST]).
    pub fn home_first() -> Self {
        Self {
            order: &STAGES_HOME_FIRST,
            ..Self::new()
        }
    }

    /// Runs 'f' as the next stage unless an earlier one failed, and records its outcome and time; returns whether it passed. The stage must be the next of [STAGES].
    pub fn stage(
        &mut self,
        name: &'static str,
        f: impl FnOnce() -> Result<String, String>,
    ) -> bool {
        assert_eq!(
            self.order.get(self.stages.len()),
            Some(&name),
            "stages run in order"
        );
        let halted = self.stages.iter().any(|s| s.status != Status::Pass);
        let start = Instant::now();
        let (status, detail) = if halted {
            (Status::Skipped, "an earlier stage did not pass".to_string())
        } else {
            match f() {
                Ok(d) => (Status::Pass, d),
                Err(d) => (Status::Fail, d),
            }
        };
        let ms = start.elapsed().as_secs_f64() * 1e3;
        self.stages.push(StageReport {
            name,
            status,
            detail,
            ms,
            jog_worst_wait_us: None,
        });
        status == Status::Pass
    }

    /// Records each commissioned bus's jog-stage worst_wait_us on the commission stage just recorded; does nothing when that stage was skipped or no bus jogged.
    pub fn set_jog_worst_wait_us(&mut self, waits: Vec<u64>) {
        if let Some(s) = self.stages.last_mut() {
            if s.name == "commission" && s.status != Status::Skipped && !waits.is_empty() {
                s.jog_worst_wait_us = Some(waits);
            }
        }
    }

    /// Why the motion stopped (the supervisor's trigger, the watchdog's reason, or "completed"), for the report.
    pub fn set_stop_reason(&mut self, reason: impl Into<String>) {
        self.stop_reason = Some(reason.into());
    }

    pub fn stages(&self) -> &[StageReport] {
        &self.stages
    }

    /// Every stage ran and passed.
    pub fn passed(&self) -> bool {
        self.stages.len() == self.order.len()
            && self.stages.iter().all(|s| s.status == Status::Pass)
    }

    /// The report: a verdict, the stop reason and every stage of [STAGES] (those never offered count as skipped).
    pub fn to_json(&self) -> String {
        let stages: Vec<String> = self
            .order
            .iter()
            .enumerate()
            .map(|(i, name)| match self.stages.get(i) {
                Some(s) => format!(
                    r#"{{"stage":"{name}","status":"{}","ms":{:.1},"detail":{}{}}}"#,
                    s.status.name(),
                    s.ms,
                    json_str(&s.detail),
                    s.jog_worst_wait_us.as_ref().map_or(String::new(), |w| {
                        let w: Vec<String> = w.iter().map(u64::to_string).collect();
                        format!(r#","jog_worst_wait_us":[{}]"#, w.join(","))
                    })
                ),
                None => format!(
                    r#"{{"stage":"{name}","status":"skipped","ms":0.0,"detail":"not reached"}}"#
                ),
            })
            .collect();
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{}","stop_reason":{},"stages":[{}]}}"#,
            if self.passed() { "pass" } else { "fail" },
            self.stop_reason
                .as_deref()
                .map_or("null".to_string(), json_str),
            stages.join(",")
        )
    }
}

/// The commission stage's jog_worst_wait_us (each commissioned bus's longest worst-cycle jog wait, us) in a control.bench_bringup/1 report; None when the report is another schema or was written before the field existed, or when no bus jogged.
pub fn jog_worst_wait_us(report: &serde_json::Value) -> Option<Vec<u64>> {
    if report["schema"] != "control.bench_bringup/1" {
        return None;
    }
    report["stages"]
        .as_array()?
        .iter()
        .find(|s| s["stage"] == "commission")?["jog_worst_wait_us"]
        .as_array()?
        .iter()
        .map(serde_json::Value::as_u64)
        .collect()
}

/// A control.bench_bringup/1 report as an operator summary: the verdict and stop reason, then one line per stage with its status, time and detail, with the commission stage's jog_worst_wait_us per bus when the report has it (older reports simply lack that part).
pub fn format_summary(report: &serde_json::Value) -> String {
    let stop = report["stop_reason"].as_str().unwrap_or("none");
    let mut out = format!(
        "bench bring-up {}: stop reason {stop}\n",
        report["verdict"].as_str().unwrap_or("fail")
    );
    let waits = jog_worst_wait_us(report);
    for s in report["stages"].as_array().into_iter().flatten() {
        let name = s["stage"].as_str().unwrap_or("?");
        out += &format!(
            "{:<12} {:<8} {:>8.1} ms  {}",
            name,
            s["status"].as_str().unwrap_or("?"),
            s["ms"].as_f64().unwrap_or(0.0),
            s["detail"].as_str().unwrap_or("")
        );
        if let ("commission", Some(w)) = (name, &waits) {
            let w: Vec<String> = w.iter().map(u64::to_string).collect();
            out += &format!("; jog worst wait per bus (us): [{}]", w.join(", "));
        }
        out += "\n";
    }
    out
}
