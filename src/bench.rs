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
    bus_ifaces: Vec<String>,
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
            bus_ifaces: Vec::new(),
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

    /// Records the CAN interface of each bus, in bus order, as the report's optional bus_ifaces.
    pub fn set_bus_ifaces(&mut self, ifaces: Vec<String>) {
        self.bus_ifaces = ifaces;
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
        .strip_suffix('}')
        .expect("the report is a JSON object")
        .to_string()
            + &match self.bus_ifaces.is_empty() {
                true => String::new(),
                false => {
                    let names: Vec<String> =
                        self.bus_ifaces.iter().map(|i| json_str(i)).collect();
                    format!(r#","bus_ifaces":[{}]"#, names.join(","))
                }
            }
            + "}"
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
    format_summary_bus(report, None)
}

/// format_summary showing only bus 'bus' of the commission jog worst waits when 'bus' is Some.
pub fn format_summary_bus(report: &serde_json::Value, bus: Option<usize>) -> String {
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
            // Adding 0.0 turns a -0.0 ms into 0.0, so a zero duration is not printed as "-0.0 ms".
            s["ms"].as_f64().unwrap_or(0.0) + 0.0,
            s["detail"].as_str().unwrap_or("")
        );
        if let ("commission", Some(w)) = (name, &waits) {
            let w: Vec<String> = w
                .iter()
                .enumerate()
                .filter(|(b, _)| bus.is_none_or(|k| k == *b))
                .map(|(_, w)| w.to_string())
                .collect();
            out += &match bus {
                Some(b) => format!("; jog worst wait bus {b} (us): [{}]", w.join(", ")),
                None => format!("; jog worst wait per bus (us): [{}]", w.join(", ")),
            };
        }
        out += "\n";
    }
    out
}

/// The jog-wait budget verdict for one control.bench_bringup/1 summary: whether any bus's jog_worst_wait_us is over 'budget_us', and the lines a summary prints for it (one SLO BREACH line per bus over budget, else one line saying the budget was met). A report without jog_worst_wait_us cannot breach.
pub fn summary_jog_wait_budget(report: &serde_json::Value, budget_us: u64) -> (bool, String) {
    summary_jog_wait_budget_bus(report, budget_us, None)
}

/// summary_jog_wait_budget judging only bus 'bus' when it is Some.
pub fn summary_jog_wait_budget_bus(
    report: &serde_json::Value,
    budget_us: u64,
    bus: Option<usize>,
) -> (bool, String) {
    let over: Vec<(usize, u64)> = jog_worst_wait_us(report)
        .unwrap_or_default()
        .into_iter()
        .enumerate()
        .filter(|(b, _)| bus.is_none_or(|k| k == *b))
        .filter(|(_, w)| *w > budget_us)
        .collect();
    let lines = if over.is_empty() {
        format!("jog wait SLO met: no bus exceeded {budget_us} us\n")
    } else {
        let mut lines = String::new();
        for (bus, w) in &over {
            lines += &format!(
                "SLO BREACH: bus {bus} jog worst wait {w} us is over the budget {budget_us} us\n"
            );
        }
        lines
    };
    (!over.is_empty(), lines)
}

/// One control.bench_bringup/1 report as a structured summary (control.bench_bringup_summary/1): verdict, stop reason, the stages with status, ms and detail, jog_worst_wait_us and bus_ifaces when the report has them, and exit_code (1 unless the verdict is pass). With a jog-wait budget it adds max_jog_wait_budget_us, slo_breached and breaching_buses ({bus, wait_us} for each bus over budget), and a breach sets exit_code 1.
pub fn summary_json(report: &serde_json::Value, budget_us: Option<u64>) -> serde_json::Value {
    summary_json_bus(report, budget_us, None)
}

/// summary_json keeping only bus 'bus' in jog_worst_wait_us and breaching_buses when 'bus' is Some; bus numbers are unchanged.
pub fn summary_json_bus(
    report: &serde_json::Value,
    budget_us: Option<u64>,
    bus: Option<usize>,
) -> serde_json::Value {
    use serde_json::json;
    let passed = report["verdict"] == "pass";
    let mut s = json!({
        "schema": "control.bench_bringup_summary/1",
        "verdict": report["verdict"],
        "stop_reason": report["stop_reason"],
        "stages": report["stages"].as_array().into_iter().flatten().map(|st| json!({
            "stage": st["stage"], "status": st["status"], "ms": st["ms"], "detail": st["detail"],
        })).collect::<Vec<_>>(),
        "exit_code": u8::from(!passed),
    });
    let waits = jog_worst_wait_us(report);
    if let Some(w) = &waits {
        let kept: Vec<serde_json::Value> = w
            .iter()
            .enumerate()
            .filter(|(b, _)| bus.is_none_or(|k| k == *b))
            .map(|(b, w)| match bus {
                Some(_) => json!({"bus": b, "jog_worst_wait_us": w}),
                None => json!(w),
            })
            .collect();
        s["jog_worst_wait_us"] = json!(kept);
    }
    if let Some(names) = report["bus_ifaces"].as_array() {
        s["bus_ifaces"] = json!(names);
    }
    if let Some(budget) = budget_us {
        let over: Vec<serde_json::Value> = waits
            .unwrap_or_default()
            .into_iter()
            .enumerate()
            .filter(|(b, _)| bus.is_none_or(|k| k == *b))
            .filter(|(_, w)| *w > budget)
            .map(|(bus, w)| json!({"bus": bus, "wait_us": w}))
            .collect();
        s["exit_code"] = json!(u8::from(!passed || !over.is_empty()));
        s["max_jog_wait_budget_us"] = json!(budget);
        s["slo_breached"] = json!(!over.is_empty());
        s["breaching_buses"] = json!(over);
    }
    s
}

/// Offline --summary reports as CSV, one row per bus in jog_worst_wait_us (one row with empty bus columns when the report has none): the report's file, verdict and stop reason, then bus and its jog_worst_wait_us; slo is empty without a budget, else ok or over_budget for that bus. Cells are RFC 4180 escaped.
pub fn summary_csv(reports: &[(String, serde_json::Value)], budget_us: Option<u64>) -> String {
    summary_csv_bus(reports, budget_us, None)
}

/// summary_csv keeping only bus 'bus' when it is Some.
pub fn summary_csv_bus(
    reports: &[(String, serde_json::Value)],
    budget_us: Option<u64>,
    bus: Option<usize>,
) -> String {
    let cell = |s: &str| {
        if s.contains([',', '"', '\n', '\r']) {
            format!("\"{}\"", s.replace('"', "\"\""))
        } else {
            s.to_string()
        }
    };
    let mut out = String::from("file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n");
    for (file, r) in reports {
        let head = [
            cell(file),
            cell(r["verdict"].as_str().unwrap_or("")),
            cell(r["stop_reason"].as_str().unwrap_or("")),
        ]
        .join(",");
        let Some(waits) = jog_worst_wait_us(r) else {
            out += &format!("{head},,,{}\n", if budget_us.is_some() { "ok" } else { "" });
            continue;
        };
        for (bus, w) in waits
            .iter()
            .enumerate()
            .filter(|(b, _)| bus.is_none_or(|k| k == *b))
        {
            let slo = match budget_us {
                None => "",
                Some(b) if *w > b => "over_budget",
                Some(_) => "ok",
            };
            out += &format!("{head},{bus},{w},{slo}\n");
        }
    }
    out
}

/// A diff's stage ms delta rounded to one decimal; rounding multiplies by 10, which overflows to infinity when a finite delta is above f64::MAX / 10, so such a delta, already whole, is kept as is instead of becoming null and printing as +0.0 ms.
fn rounded_delta(d: f64) -> f64 {
    match (d * 10.0).round() / 10.0 {
        r if r.is_finite() || !d.is_finite() => r,
        _ => d,
    }
}

/// Compares two control.bench_bringup/1 reports offline: the verdict transition, each stage's status transition and duration delta, and per-bus jog_worst_wait_us deltas for buses present in both (empty when either report predates the field). 'regressed' is true when a passing run now fails or a stage that passed before no longer passes.
pub fn diff_reports(before: &serde_json::Value, after: &serde_json::Value) -> serde_json::Value {
    use serde_json::json;
    let pass = |r: &serde_json::Value| r["verdict"] == "pass";
    let transition = match (pass(before), pass(after)) {
        (true, false) => "regressed",
        (false, true) => "improved",
        (true, true) => "unchanged_pass",
        (false, false) => "unchanged_fail",
    };
    let stages_of = |r: &serde_json::Value| r["stages"].as_array().cloned().unwrap_or_default();
    let (sb, sa) = (stages_of(before), stages_of(after));
    let mut stages = Vec::new();
    let mut stage_regressed = false;
    for b in &sb {
        let Some(a) = sa.iter().find(|a| a["stage"] == b["stage"]) else {
            continue;
        };
        let (pb, pa) = (b["status"] == "pass", a["status"] == "pass");
        stage_regressed |= pb && !pa;
        stages.push(json!({
            "stage": b["stage"],
            "before": b["status"],
            "after": a["status"],
            "change": if pb && !pa { "regressed" } else if !pb && pa { "improved" } else { "unchanged" },
            "ms_delta": rounded_delta(
                a["ms"].as_f64().unwrap_or(0.0) - b["ms"].as_f64().unwrap_or(0.0),
            ),
        }));
    }
    let jog_worst_wait_us_delta: Vec<serde_json::Value> = match (jog_worst_wait_us(before), jog_worst_wait_us(after)) {
        (Some(wb), Some(wa)) => wb
            .iter()
            .zip(&wa)
            .enumerate()
            .map(|(bus, (b, a))| json!({"bus": bus, "before": b, "after": a, "delta": *a as i64 - *b as i64}))
            .collect(),
        _ => Vec::new(),
    };
    let regressed = transition == "regressed" || stage_regressed;
    json!({
        "schema": "control.bench_bringup_diff/1",
        "transition": transition,
        "before_verdict": before["verdict"],
        "after_verdict": after["verdict"],
        "regressed": regressed,
        "stages": stages,
        "jog_worst_wait_us_delta": jog_worst_wait_us_delta,
        "exit_code": u8::from(regressed),
    })
}

/// A bench bring-up diff (control.bench_bringup_diff/1) as an operator summary: the verdict transition, one line per stage whose status changed or that took a different time, the jog wait deltas, and the verdict.
pub fn render_diff(d: &serde_json::Value) -> String {
    let mut out = format!(
        "bench bring-up diff: {} -> {} ({})\n",
        d["before_verdict"].as_str().unwrap_or("?"),
        d["after_verdict"].as_str().unwrap_or("?"),
        d["transition"].as_str().unwrap_or("?")
    );
    for s in d["stages"].as_array().into_iter().flatten() {
        out += &format!(
            "{:<12} {} -> {} ({}) {:+.1} ms\n",
            s["stage"].as_str().unwrap_or("?"),
            s["before"].as_str().unwrap_or("?"),
            s["after"].as_str().unwrap_or("?"),
            s["change"].as_str().unwrap_or("?"),
            s["ms_delta"].as_f64().unwrap_or(0.0) + 0.0
        );
    }
    for w in d["jog_worst_wait_us_delta"]
        .as_array()
        .into_iter()
        .flatten()
    {
        out += &format!(
            "jog worst wait bus {}: {} -> {} us ({:+})\n",
            w["bus"],
            w["before"],
            w["after"],
            w["delta"].as_i64().unwrap_or(0)
        );
    }
    out += if d["regressed"] == true {
        "REGRESSED: the later bring-up is worse\n"
    } else {
        "NOT REGRESSED: nothing that passed before fails now\n"
    };
    for b in d["breaching_buses"].as_array().into_iter().flatten() {
        out += &format!(
            "SLO BREACH: bus {} jog worst wait {} us is over the budget {} us\n",
            b["bus"], b["after_us"], d["max_jog_wait_budget_us"]
        );
    }
    if let Some(budget) = d["max_jog_wait_budget_us"]
        .as_u64()
        .filter(|_| d["slo_breached"] == false)
    {
        out += &format!("jog wait SLO met: no bus exceeded {budget} us\n");
    }
    for b in d["delta_breaching_buses"].as_array().into_iter().flatten() {
        out +=
            &format!(
            "JOG WAIT REGRESSION: bus {} jog worst wait rose +{} us, over the delta budget {} us\n",
            b["bus"], b["delta"].as_i64().unwrap_or(0), d["max_jog_wait_delta_budget_us"]
        );
    }
    if let Some(budget) = d["max_jog_wait_delta_budget_us"]
        .as_u64()
        .filter(|_| d["jog_wait_delta_breached"] == false)
    {
        out += &format!("jog wait delta met: no bus rose by more than {budget} us\n");
    }
    out
}

/// Checks the later report of a bench bring-up diff (control.bench_bringup_diff/1) against a jog-wait budget: adds max_jog_wait_budget_us, slo_breached and breaching_buses (each bus of 'after' whose jog_worst_wait_us is over the budget, with that wait), and sets exit_code 1 when a bus breaches, even if nothing regressed. A later report without jog_worst_wait_us cannot breach.
pub fn apply_diff_jog_wait_budget(
    mut d: serde_json::Value,
    after: &serde_json::Value,
    budget_us: u64,
) -> serde_json::Value {
    use serde_json::json;
    let breaching: Vec<serde_json::Value> = jog_worst_wait_us(after)
        .unwrap_or_default()
        .iter()
        .enumerate()
        .filter(|(_, w)| **w > budget_us)
        .map(|(bus, w)| json!({"bus": bus, "after_us": w}))
        .collect();
    let breached = !breaching.is_empty();
    if breached {
        d["exit_code"] = json!(1);
    }
    d["max_jog_wait_budget_us"] = json!(budget_us);
    d["slo_breached"] = json!(breached);
    d["breaching_buses"] = json!(breaching);
    d
}

/// Summarizes saved control.bench_bringup/1 reports offline, in the order given (the last is the latest): run counts and pass rate, each stage's pass, fail and skipped counts with its median and max duration over the runs that reached it, and per bus the jog_worst_wait_us samples, min, max and latest over the runs that recorded it (older reports without it are ignored).
pub fn trend_reports(reports: &[serde_json::Value]) -> serde_json::Value {
    use serde_json::json;
    // Rounding multiplies by 10, which overflows to infinity for a finite ms above f64::MAX / 10; such a value is already whole, so it is kept as is instead of becoming null and printing as "- ms".
    let round1 = |x: f64| {
        let r = (x * 10.0).round() / 10.0;
        if r.is_finite() || !x.is_finite() {
            r
        } else {
            x
        }
    };
    let passed = reports.iter().filter(|r| r["verdict"] == "pass").count();
    let latest = reports
        .last()
        .map(|r| r["verdict"].clone())
        .unwrap_or(serde_json::Value::Null);
    let mut names: Vec<String> = Vec::new();
    for s in reports
        .iter()
        .flat_map(|r| r["stages"].as_array().into_iter().flatten())
    {
        if let Some(n) = s["stage"].as_str() {
            if !names.iter().any(|k| k == n) {
                names.push(n.to_string());
            }
        }
    }
    let stages: Vec<serde_json::Value> = names
        .iter()
        .map(|name| {
            let seen: Vec<&serde_json::Value> = reports
                .iter()
                .flat_map(|r| r["stages"].as_array().into_iter().flatten())
                .filter(|s| s["stage"] == name.as_str())
                .collect();
            let count = |status: &str| seen.iter().filter(|s| s["status"] == status).count();
            let mut ms: Vec<f64> = seen
                .iter()
                .filter(|s| s["status"] != "skipped")
                .filter_map(|s| s["ms"].as_f64())
                .collect();
            ms.sort_by(f64::total_cmp);
            let median = match ms.len() {
                0 => None,
                n if n % 2 == 1 => Some(ms[n / 2]),
                // Two finite ms above f64::MAX / 2 overflow their sum, so the mean is taken as half of each instead.
                n => Some(match ms[n / 2 - 1] + ms[n / 2] {
                    sum if sum.is_finite() => sum / 2.0,
                    _ => ms[n / 2 - 1] / 2.0 + ms[n / 2] / 2.0,
                }),
            };
            json!({"stage": name, "pass": count("pass"), "fail": count("fail"), "skipped": count("skipped"),
                "median_ms": median.map(round1), "max_ms": ms.last().map(|m| round1(*m))})
        })
        .collect();
    let waits: Vec<Vec<u64>> = reports.iter().filter_map(jog_worst_wait_us).collect();
    let buses = waits.iter().map(Vec::len).max().unwrap_or(0);
    let jog: Vec<serde_json::Value> = (0..buses)
        .map(|bus| {
            let v: Vec<u64> = waits.iter().filter_map(|w| w.get(bus).copied()).collect();
            json!({"bus": bus, "samples": v.len(), "min_us": v.iter().min(), "max_us": v.iter().max(), "latest_us": v.last()})
        })
        .collect();
    json!({
        "schema": "control.bench_bringup_trend/1",
        "run_count": reports.len(),
        "passed_count": passed,
        "failed_count": reports.len() - passed,
        "pass_rate_pct": if reports.is_empty() { 0.0 } else { round1(passed as f64 / reports.len() as f64 * 100.0) },
        "latest_verdict": latest,
        "all_passed": passed == reports.len(),
        "latest_passed": latest == "pass",
        "stages": stages,
        "jog_worst_wait_us": jog,
        "exit_code": u8::from(passed != reports.len()),
    })
}

/// A bench bring-up trend (control.bench_bringup_trend/1) as an operator summary: totals, one line per stage, one line per bus's jog waits, and the verdict.
pub fn render_trend(t: &serde_json::Value) -> String {
    let ms = |v: &serde_json::Value| {
        v.as_f64()
            .map_or("- ms".to_string(), |m| format!("{:.1} ms", m + 0.0))
    };
    let mut out = match t["total_runs"].as_u64() {
        Some(total) => format!("window: last {} of {total} runs\n", t["run_count"]),
        None => String::new(),
    };
    out += &format!(
        "bench bring-up trend: {} runs, {} passed, {} failed, pass rate {:.1}%, latest {}\n",
        t["run_count"],
        t["passed_count"],
        t["failed_count"],
        t["pass_rate_pct"].as_f64().unwrap_or(0.0),
        t["latest_verdict"].as_str().unwrap_or("?")
    );
    for s in t["stages"].as_array().into_iter().flatten() {
        out += &format!(
            "{:<12} pass {} fail {} skipped {}  median {} max {}\n",
            s["stage"].as_str().unwrap_or("?"),
            s["pass"],
            s["fail"],
            s["skipped"],
            ms(&s["median_ms"]),
            ms(&s["max_ms"])
        );
    }
    for j in t["jog_worst_wait_us"].as_array().into_iter().flatten() {
        out += &format!(
            "jog worst wait bus {}: samples {}, min {} us, max {} us, latest {} us\n",
            j["bus"], j["samples"], j["min_us"], j["max_us"], j["latest_us"]
        );
    }
    for r in t["breaching_runs"].as_array().into_iter().flatten() {
        out += &format!(
            "SLO BREACH: run {} bus {} jog worst wait {} us is over the budget {} us\n",
            r["run"], r["bus"], r["wait_us"], t["max_jog_wait_budget_us"]
        );
    }
    for b in t["breaching_buses"].as_array().into_iter().flatten() {
        out += &format!(
            "SLO BREACH: bus {} jog worst wait max {} us is over the budget {} us\n",
            b["bus"], b["max_us"], t["max_jog_wait_budget_us"]
        );
    }
    if let Some(budget) = t["max_jog_wait_budget_us"]
        .as_u64()
        .filter(|_| t["slo_breached"] == false)
    {
        out += &format!("jog wait SLO met: no bus exceeded {budget} us\n");
    }
    for j in t["delta_breaching_jumps"].as_array().into_iter().flatten() {
        out += &format!(
            "JOG WAIT REGRESSION: run {} bus {} jog worst wait rose +{} us from run {}, over the delta budget {} us\n",
            j["run"], j["bus"], j["delta_us"], j["from_run"], t["max_jog_wait_delta_budget_us"]
        );
    }
    if let Some(budget) = t["max_jog_wait_delta_budget_us"]
        .as_u64()
        .filter(|_| t["jog_wait_delta_breached"] == false)
    {
        out += &format!(
            "jog wait delta met: no bus rose by more than {budget} us between consecutive runs\n"
        );
    }
    for b in t["drift_breaching_buses"].as_array().into_iter().flatten() {
        out += &format!(
            "JOG WAIT DRIFT: bus {} jog worst wait rose +{} us from run {} ({} us) to run {} ({} us), over the drift budget {} us\n",
            b["bus"], b["drift_us"], b["first_run"], b["first_us"], b["latest_run"], b["latest_us"], t["max_jog_wait_drift_budget_us"]
        );
    }
    if let Some(budget) = t["max_jog_wait_drift_budget_us"]
        .as_u64()
        .filter(|_| t["jog_wait_drift_breached"] == false)
    {
        out += &format!(
            "jog wait drift met: no bus rose by more than {budget} us from its first recording run to its latest\n"
        );
    }
    out += if t["all_passed"] == true {
        "ALL PASSED: every bring-up passed\n"
    } else {
        "FAILED RUNS: at least one bring-up did not pass\n"
    };
    out
}

/// Checks a bench bring-up trend (control.bench_bringup_trend/1) against a jog-wait budget: adds max_jog_wait_budget_us, slo_breached and breaching_buses (each bus whose max_us is over the budget, with that max), and sets exit_code 1 when a bus breaches, even if every run passed. Buses that never recorded jog_worst_wait_us cannot breach.
pub fn apply_jog_wait_budget(
    mut t: serde_json::Value,
    budget_us: u64,
    reports: &[serde_json::Value],
) -> serde_json::Value {
    use serde_json::json;
    let breaching: Vec<serde_json::Value> = t["jog_worst_wait_us"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|j| j["max_us"].as_u64().is_some_and(|m| m > budget_us))
        .map(|j| json!({"bus": j["bus"], "max_us": j["max_us"]}))
        .collect();
    let breached = !breaching.is_empty();
    if breached {
        t["exit_code"] = json!(1);
    }
    t["max_jog_wait_budget_us"] = json!(budget_us);
    t["slo_breached"] = json!(breached);
    t["breaching_buses"] = json!(breaching);
    // Which runs breached, by 1-based position in the series, so an operator can open that report.
    let runs: Vec<serde_json::Value> = reports
        .iter()
        .enumerate()
        .flat_map(|(i, r)| {
            jog_worst_wait_us(r)
                .unwrap_or_default()
                .into_iter()
                .enumerate()
                .filter(|(_, w)| *w > budget_us)
                .map(|(bus, w)| json!({"run": i + 1, "bus": bus, "wait_us": w}))
                .collect::<Vec<_>>()
        })
        .collect();
    t["breaching_runs"] = json!(runs);
    t
}

/// Checks a bench bring-up diff (control.bench_bringup_diff/1) for jog-wait regressions: adds max_jog_wait_delta_budget_us, jog_wait_delta_breached and delta_breaching_buses (each bus whose jog_worst_wait_us rose by more than 'budget_us' from before to after, with that delta), and sets exit_code 1 when a bus breaches, even if nothing regressed. A diff without per-bus deltas cannot breach.
pub fn apply_diff_jog_wait_delta(mut d: serde_json::Value, budget_us: u64) -> serde_json::Value {
    use serde_json::json;
    let breaching: Vec<serde_json::Value> = d["jog_worst_wait_us_delta"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|w| w["delta"].as_i64().is_some_and(|x| x > budget_us as i64))
        .map(|w| json!({"bus": w["bus"], "delta": w["delta"]}))
        .collect();
    let breached = !breaching.is_empty();
    if breached {
        d["exit_code"] = json!(1);
    }
    d["max_jog_wait_delta_budget_us"] = json!(budget_us);
    d["jog_wait_delta_breached"] = json!(breached);
    d["delta_breaching_buses"] = json!(breaching);
    d
}

/// Checks a bench bring-up trend (control.bench_bringup_trend/1) for jog-wait jumps between consecutive runs: adds max_jog_wait_delta_budget_us, jog_wait_delta_breached and delta_breaching_jumps (each step where a bus's jog_worst_wait_us rose by more than 'budget_us' from its previous recording run to 'run', both 1-based positions in the series, with that rise), and sets exit_code 1 when a step breaches, even if every run passed. Runs without jog_worst_wait_us are skipped, so each comparison is with the latest earlier run that recorded it.
pub fn apply_trend_jog_wait_delta(
    mut t: serde_json::Value,
    budget_us: u64,
    reports: &[serde_json::Value],
) -> serde_json::Value {
    use serde_json::json;
    let recorded: Vec<(usize, Vec<u64>)> = reports
        .iter()
        .enumerate()
        .filter_map(|(i, r)| jog_worst_wait_us(r).map(|w| (i + 1, w)))
        .collect();
    let mut jumps = Vec::new();
    for pair in recorded.windows(2) {
        let ((from, prev), (run, cur)) = (&pair[0], &pair[1]);
        for (bus, (a, b)) in prev.iter().zip(cur).enumerate() {
            if b.saturating_sub(*a) > budget_us && b > a {
                jumps.push(json!({"run": run, "from_run": from, "bus": bus, "delta_us": b - a}));
            }
        }
    }
    let breached = !jumps.is_empty();
    if breached {
        t["exit_code"] = json!(1);
    }
    t["max_jog_wait_delta_budget_us"] = json!(budget_us);
    t["jog_wait_delta_breached"] = json!(breached);
    t["delta_breaching_jumps"] = json!(jumps);
    t
}

/// Checks a bench bring-up trend (control.bench_bringup_trend/1) for cumulative jog-wait drift: adds max_jog_wait_drift_budget_us, jog_wait_drift_breached and drift_breaching_buses (each bus whose jog_worst_wait_us rose by more than 'budget_us' from its first recording run to its latest, with both runs as 1-based positions, both waits and the rise), and sets exit_code 1 when a bus breaches, even if every run passed. A bus recorded by fewer than two runs cannot drift.
pub fn apply_trend_jog_wait_drift(
    mut t: serde_json::Value,
    budget_us: u64,
    reports: &[serde_json::Value],
) -> serde_json::Value {
    use serde_json::json;
    let recorded: Vec<(usize, Vec<u64>)> = reports
        .iter()
        .enumerate()
        .filter_map(|(i, r)| jog_worst_wait_us(r).map(|w| (i + 1, w)))
        .collect();
    let mut breaching = Vec::new();
    if let (Some((first_run, first)), Some((latest_run, latest))) = (
        recorded.first(),
        recorded.last().filter(|_| recorded.len() > 1),
    ) {
        for (bus, (a, b)) in first.iter().zip(latest).enumerate() {
            if b > a && b - a > budget_us {
                breaching.push(json!({"bus": bus, "first_run": first_run, "first_us": a, "latest_run": latest_run, "latest_us": b, "drift_us": b - a}));
            }
        }
    }
    let breached = !breaching.is_empty();
    if breached {
        t["exit_code"] = json!(1);
    }
    t["max_jog_wait_drift_budget_us"] = json!(budget_us);
    t["jog_wait_drift_breached"] = json!(breached);
    t["drift_breaching_buses"] = json!(breaching);
    t
}

/// Marks a bench bring-up trend (control.bench_bringup_trend/1) computed over the latest runs of a longer series: adds total_runs, the number of reports before --last N kept only the latest ones, so JSON and text say which window the trend covers.
pub fn mark_trend_window(mut t: serde_json::Value, total_runs: usize) -> serde_json::Value {
    t["total_runs"] = serde_json::json!(total_runs);
    t
}

/// A bench bring-up trend's runs as CSV, one row per run and bus in series order (run is the 1-based position): run,verdict,bus,jog_worst_wait_us,delta_us (the rise from the bus's previous recording run, negative for a fall),slo (over_budget, delta_breach or drift_breach joined by ';', ok when none, empty without any jog-wait gate). A run without jog waits is one row with an empty bus. verdict is quoted when it holds a comma, quote or newline.
pub fn trend_csv(
    reports: &[serde_json::Value],
    t: &serde_json::Value,
    bus: Option<usize>,
) -> String {
    let cell = |s: &str| {
        if s.contains([',', '"', '\n', '\r']) {
            format!("\"{}\"", s.replace('"', "\"\""))
        } else {
            s.to_string()
        }
    };
    let gated = [
        "max_jog_wait_budget_us",
        "max_jog_wait_delta_budget_us",
        "max_jog_wait_drift_budget_us",
    ]
    .iter()
    .any(|k| t[k].is_u64());
    let listed = |key: &str, run: usize, bus: usize| {
        t[key].as_array().into_iter().flatten().any(|e| {
            e["bus"].as_u64() == Some(bus as u64)
                && e.get("run").is_none_or(|r| r.as_u64() == Some(run as u64))
        })
    };
    let latest = reports
        .iter()
        .rposition(|r| jog_worst_wait_us(r).is_some())
        .map(|i| i + 1);
    let plain = if gated { "ok" } else { "" };
    let mut out = String::from("run,verdict,bus,jog_worst_wait_us,delta_us,slo\n");
    let mut prev: Option<Vec<u64>> = None;
    for (i, r) in reports.iter().enumerate() {
        let run = i + 1;
        let verdict = cell(r["verdict"].as_str().unwrap_or(""));
        let Some(waits) = jog_worst_wait_us(r) else {
            out += &format!("{run},{verdict},,,,{plain}\n");
            continue;
        };
        for (b, w) in waits
            .iter()
            .enumerate()
            .filter(|(b, _)| bus.is_none_or(|k| k == *b))
        {
            let bus = b;
            let delta = prev
                .as_ref()
                .and_then(|p| p.get(bus))
                .map_or(String::new(), |p| (*w as i64 - *p as i64).to_string());
            let mut slo: Vec<&str> = Vec::new();
            if listed("breaching_runs", run, bus) {
                slo.push("over_budget");
            }
            if listed("delta_breaching_jumps", run, bus) {
                slo.push("delta_breach");
            }
            if listed("drift_breaching_buses", run, bus) && latest == Some(run) {
                slo.push("drift_breach");
            }
            let slo = if !gated {
                String::new()
            } else if slo.is_empty() {
                "ok".to_string()
            } else {
                slo.join(";")
            };
            out += &format!("{run},{verdict},{bus},{w},{delta},{slo}\n");
        }
        prev = Some(waits);
    }
    out
}

/// A bench bring-up diff (control.bench_bringup_diff/1, after its jog-wait gates and --bus filter ran) as CSV: one row per bus in jog_worst_wait_us_delta with the before and after verdicts and the transition, or one row with empty bus columns when no bus recorded waits on both sides; slo is empty without a gate, else ok or the bus's breaches (over_budget, delta_breach) joined by ';'. Cells are RFC 4180 escaped.
pub fn diff_csv(d: &serde_json::Value) -> String {
    let cell = |s: &str| {
        if s.contains([',', '"', '\n', '\r']) {
            format!("\"{}\"", s.replace('"', "\"\""))
        } else {
            s.to_string()
        }
    };
    let gated = ["max_jog_wait_budget_us", "max_jog_wait_delta_budget_us"]
        .iter()
        .any(|k| d[k].is_u64());
    let listed = |key: &str, bus: u64| {
        d[key]
            .as_array()
            .into_iter()
            .flatten()
            .any(|e| e["bus"].as_u64() == Some(bus))
    };
    let head = ["before_verdict", "after_verdict", "transition"]
        .map(|k| cell(d[k].as_str().unwrap_or("")))
        .join(",");
    let num = |v: &serde_json::Value| v.as_i64().map_or(String::new(), |n| n.to_string());
    let mut out = String::from(
        "before_verdict,after_verdict,transition,bus,before_us,after_us,delta_us,slo\n",
    );
    let rows = d["jog_worst_wait_us_delta"]
        .as_array()
        .cloned()
        .unwrap_or_default();
    if rows.is_empty() {
        out += &format!("{head},,,,{}\n", if gated { "ok" } else { "" });
    }
    for r in &rows {
        let bus = r["bus"].as_u64().unwrap_or(0);
        let mut slo: Vec<&str> = Vec::new();
        if listed("breaching_buses", bus) {
            slo.push("over_budget");
        }
        if listed("delta_breaching_buses", bus) {
            slo.push("delta_breach");
        }
        let slo = if !gated {
            String::new()
        } else if slo.is_empty() {
            "ok".to_string()
        } else {
            slo.join(";")
        };
        out += &format!(
            "{head},{bus},{},{},{},{slo}\n",
            num(&r["before"]),
            num(&r["after"]),
            num(&r["delta"])
        );
    }
    out
}

/// The bus index a --trend --bus selector names: a decimal index, or the index of the name in the reports' bus_ifaces, else the index N of a "bus N (iface)" mention in any stage detail of the reports (for reports written before bus_ifaces); None when no report ties the name to a bus.
pub fn trend_bus_index(reports: &[serde_json::Value], selector: &str) -> Option<usize> {
    if let Ok(i) = selector.parse::<usize>() {
        return Some(i);
    }
    let recorded = reports
        .iter()
        .filter_map(|r| r["bus_ifaces"].as_array())
        .find_map(|names| names.iter().position(|n| n == selector));
    if recorded.is_some() {
        return recorded;
    }
    let needle = format!("({selector})");
    reports
        .iter()
        .flat_map(|r| r["stages"].as_array().into_iter().flatten())
        .filter_map(|s| s["detail"].as_str())
        .flat_map(|d| d.match_indices("bus ").map(move |(at, _)| &d[at + 4..]))
        .find_map(|rest| {
            let (n, tail) = rest.split_once(' ')?;
            tail.starts_with(&needle).then(|| n.parse().ok()).flatten()
        })
}

/// Keeps only bus 'bus' in a bench bring-up trend (control.bench_bringup_trend/1) after its jog-wait gates ran: drops the other buses from jog_worst_wait_us and from the budget, delta and drift breach lists, recomputes each gate's breached flag from what remains, and sets exit_code from the run verdicts and the remaining breaches, so a breach on another bus does not fail the selected bus. Bus numbers are unchanged.
pub fn filter_trend_bus(mut t: serde_json::Value, bus: usize) -> serde_json::Value {
    use serde_json::json;
    let mine = |e: &serde_json::Value| e["bus"].as_u64() == Some(bus as u64);
    for key in [
        "jog_worst_wait_us",
        "breaching_buses",
        "breaching_runs",
        "delta_breaching_jumps",
        "drift_breaching_buses",
    ] {
        if let Some(list) = t[key].as_array() {
            let kept: Vec<serde_json::Value> = list.iter().filter(|e| mine(e)).cloned().collect();
            t[key] = json!(kept);
        }
    }
    let mut breached = t["all_passed"] == false;
    for (flag, list) in [
        ("slo_breached", "breaching_buses"),
        ("jog_wait_delta_breached", "delta_breaching_jumps"),
        ("jog_wait_drift_breached", "drift_breaching_buses"),
    ] {
        if t[flag].is_boolean() {
            let b = t[list].as_array().is_some_and(|l| !l.is_empty());
            breached |= b;
            t[flag] = json!(b);
        }
    }
    t["exit_code"] = json!(u8::from(breached));
    t
}

/// Keeps only bus 'bus' in a bench bring-up diff (control.bench_bringup_diff/1) after its jog-wait gates ran: drops the other buses from jog_worst_wait_us_delta and from the budget and delta breach lists, recomputes each gate's breached flag from what remains, and sets exit_code from 'regressed' and the remaining breaches, so a jog-wait breach on another bus does not fail the selected bus. Bus numbers are unchanged.
pub fn filter_diff_bus(mut d: serde_json::Value, bus: usize) -> serde_json::Value {
    use serde_json::json;
    for key in [
        "jog_worst_wait_us_delta",
        "breaching_buses",
        "delta_breaching_buses",
    ] {
        if let Some(list) = d[key].as_array() {
            let kept: Vec<serde_json::Value> = list
                .iter()
                .filter(|e| e["bus"].as_u64() == Some(bus as u64))
                .cloned()
                .collect();
            d[key] = json!(kept);
        }
    }
    let mut breached = d["regressed"] == true;
    for (flag, list) in [
        ("slo_breached", "breaching_buses"),
        ("jog_wait_delta_breached", "delta_breaching_buses"),
    ] {
        if d[flag].is_boolean() {
            let b = d[list].as_array().is_some_and(|l| !l.is_empty());
            breached |= b;
            d[flag] = json!(b);
        }
    }
    d["exit_code"] = json!(u8::from(breached));
    d
}

/// Writes 'text' to 'path' atomically: a sibling temporary file in the same directory is written and synced, then renamed over 'path', so a reader never sees a partial file. Fails if the parent directory does not exist.
pub fn write_atomic(path: &str, text: &str) -> Result<(), String> {
    use std::io::Write;
    let target = std::path::Path::new(path);
    let dir = target
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(std::path::Path::new("."));
    if !dir.is_dir() {
        return Err(format!(
            "--out {path}: the directory {} does not exist",
            dir.display()
        ));
    }
    let name = target
        .file_name()
        .ok_or_else(|| format!("--out {path} is not a file path"))?
        .to_string_lossy();
    let tmp = dir.join(format!(".{name}.{}.tmp", std::process::id()));
    let write = || -> std::io::Result<()> {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(text.as_bytes())?;
        f.sync_all()
    };
    write()
        .and_then(|()| std::fs::rename(&tmp, target))
        .map_err(|e| {
            let _ = std::fs::remove_file(&tmp);
            format!("cannot write --out {path}: {e}")
        })
}
