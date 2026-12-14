//! The bench bring-up sequence as one fail-closed run: bench check, commissioning, homing, the synchronised move, the safe stop, each timed and reported, with the first failure skipping every later stage so nothing moves after a check that did not pass, and one JSON report of the lot.

use std::time::Instant;

use crate::report::json_str;

/// The stages, in the only order they run.
pub const STAGES: [&str; 5] = ["bench_check", "commission", "home", "move", "safe_stop"];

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
}

/// A run in progress: stages are offered in order, and after one fails the rest are recorded as skipped without running.
#[derive(Default)]
pub struct Sequence {
    stages: Vec<StageReport>,
    stop_reason: Option<String>,
}

impl Sequence {
    pub fn new() -> Self {
        Self::default()
    }

    /// Runs 'f' as the next stage unless an earlier one failed, and records its outcome and time; returns whether it passed. The stage must be the next of [STAGES].
    pub fn stage(
        &mut self,
        name: &'static str,
        f: impl FnOnce() -> Result<String, String>,
    ) -> bool {
        assert_eq!(
            STAGES.get(self.stages.len()),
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
        });
        status == Status::Pass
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
        self.stages.len() == STAGES.len() && self.stages.iter().all(|s| s.status == Status::Pass)
    }

    /// The report: a verdict, the stop reason and every stage of [STAGES] (those never offered count as skipped).
    pub fn to_json(&self) -> String {
        let stages: Vec<String> = STAGES
            .iter()
            .enumerate()
            .map(|(i, name)| match self.stages.get(i) {
                Some(s) => format!(
                    r#"{{"stage":"{name}","status":"{}","ms":{:.1},"detail":{}}}"#,
                    s.status.name(),
                    s.ms,
                    json_str(&s.detail)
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
