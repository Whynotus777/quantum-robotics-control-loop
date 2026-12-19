//! The bench bring-up sequence's fail-closed contract: with a failure injected at each stage in turn, every earlier stage passes, that one fails with its detail, every later stage is skipped and its work never runs, and the one JSON report carries the verdict, per-stage status and time, and the stop reason.

use std::cell::Cell;

use quantum_control_core::bench::{Sequence, Status, STAGES};

/// Runs every stage with 'fail_at' failing (none: all pass); returns the sequence and how many stage bodies ran.
fn run(fail_at: Option<usize>) -> (Sequence, usize) {
    let ran = Cell::new(0);
    let mut seq = Sequence::new();
    for (i, name) in STAGES.iter().enumerate() {
        seq.stage(name, || {
            ran.set(ran.get() + 1);
            if fail_at == Some(i) {
                Err(format!("injected failure in {name}"))
            } else {
                Ok(format!("{name} ok"))
            }
        });
    }
    seq.set_stop_reason(if fail_at.is_some() {
        "stopped: injected"
    } else {
        "completed"
    });
    (seq, ran.get())
}

#[test]
fn a_failure_at_any_stage_skips_every_later_stage_without_running_it() {
    for (fail, failing) in STAGES.iter().enumerate() {
        let (seq, ran) = run(Some(fail));
        assert_eq!(
            ran,
            fail + 1,
            "stage bodies run up to and including the failure only"
        );
        assert!(!seq.passed());
        for (i, s) in seq.stages().iter().enumerate() {
            let want = match i.cmp(&fail) {
                std::cmp::Ordering::Less => Status::Pass,
                std::cmp::Ordering::Equal => Status::Fail,
                std::cmp::Ordering::Greater => Status::Skipped,
            };
            assert_eq!(
                (s.name, s.status),
                (STAGES[i], want),
                "failing at {}",
                failing
            );
        }
        let v: serde_json::Value = serde_json::from_str(&seq.to_json()).unwrap();
        assert_eq!(v["verdict"], "fail");
        assert_eq!(v["stop_reason"], "stopped: injected");
        assert_eq!(
            v["stages"][fail]["detail"],
            format!("injected failure in {}", failing)
        );
        assert!(v["stages"]
            .as_array()
            .unwrap()
            .iter()
            .all(|s| s["ms"].is_f64()));
    }
}

#[test]
fn a_clean_run_passes_every_stage_and_reports_the_stop_reason() {
    let (seq, ran) = run(None);
    assert_eq!((ran, seq.passed()), (STAGES.len(), true));
    let v: serde_json::Value = serde_json::from_str(&seq.to_json()).unwrap();
    assert_eq!(
        (v["verdict"].as_str(), v["stop_reason"].as_str()),
        (Some("pass"), Some("completed"))
    );
    assert_eq!(v["schema"], "control.bench_bringup/1");
}

#[test]
fn stages_not_offered_are_reported_skipped_and_the_run_is_not_a_pass() {
    let mut seq = Sequence::new();
    assert!(seq.stage("bench_check", || Ok("fine".into())));
    let v: serde_json::Value = serde_json::from_str(&seq.to_json()).unwrap();
    assert_eq!(v["verdict"], "fail");
    assert_eq!(v["stages"][3]["status"], "skipped");
    assert!(v["stop_reason"].is_null());
}

#[test]
#[should_panic(expected = "stages run in order")]
fn a_stage_out_of_order_is_refused() {
    Sequence::new().stage("move", || Ok(String::new()));
}

#[test]
fn the_commission_stage_carries_each_bus_jog_worst_wait_and_other_stages_and_skipped_commission_do_not(
) {
    let mut seq = Sequence::new();
    assert!(seq.stage("bench_check", || Ok("fine".into())));
    assert!(!seq.stage("commission", || Err("jog stopped".into())));
    seq.set_jog_worst_wait_us(vec![6997, 558]);
    let v: serde_json::Value = serde_json::from_str(&seq.to_json()).unwrap();
    assert_eq!(
        v["stages"][1]["jog_worst_wait_us"],
        serde_json::json!([6997, 558]),
        "{v}"
    );
    assert!(v["stages"][0].get("jog_worst_wait_us").is_none(), "{v}");

    let mut skipped = Sequence::new();
    assert!(!skipped.stage("bench_check", || Err("late".into())));
    skipped.stage("commission", || Ok("never".into()));
    skipped.set_jog_worst_wait_us(vec![6997]);
    let v: serde_json::Value = serde_json::from_str(&skipped.to_json()).unwrap();
    assert_eq!(v["stages"][1]["status"], "skipped");
    assert!(v["stages"][1].get("jog_worst_wait_us").is_none(), "{v}");

    let mut unrecorded = Sequence::new();
    unrecorded.stage("bench_check", || Ok("fine".into()));
    unrecorded.stage("commission", || Ok("fine".into()));
    let v: serde_json::Value = serde_json::from_str(&unrecorded.to_json()).unwrap();
    assert!(
        v["stages"]
            .as_array()
            .unwrap()
            .iter()
            .all(|s| s.get("jog_worst_wait_us").is_none()),
        "{v}"
    );
}

#[test]
fn the_reader_gives_the_commission_jog_worst_waits_and_none_for_older_or_foreign_reports() {
    use quantum_control_core::bench::jog_worst_wait_us;
    let mut seq = Sequence::new();
    seq.stage("bench_check", || Ok("fine".into()));
    seq.stage("commission", || Ok("fine".into()));
    seq.set_jog_worst_wait_us(vec![6997, 558]);
    let new: serde_json::Value = serde_json::from_str(&seq.to_json()).unwrap();
    assert_eq!(jog_worst_wait_us(&new), Some(vec![6997, 558]));
    let legacy: serde_json::Value = serde_json::from_str(r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"commission","status":"fail","ms":1.0,"detail":"jog stopped"}]}"#).unwrap();
    assert_eq!(jog_worst_wait_us(&legacy), None);
    let commission: serde_json::Value = serde_json::from_str(r#"{"schema":"control.commission/1","stages":[{"stage":"commission","jog_worst_wait_us":[1]}]}"#).unwrap();
    assert_eq!(jog_worst_wait_us(&commission), None);
}

fn summary_of(json: &str) -> String {
    quantum_control_core::bench::format_summary(&serde_json::from_str(json).unwrap())
}

#[test]
fn the_summary_of_a_passing_report_lists_every_stage_and_the_commission_jog_waits() {
    let mut seq = Sequence::new();
    for name in ["bench_check", "commission"] {
        seq.stage(name, || Ok("fine".into()));
    }
    seq.set_jog_worst_wait_us(vec![525, 480]);
    for name in ["home", "move", "safe_stop"] {
        seq.stage(name, || Ok("fine".into()));
    }
    seq.set_stop_reason("completed");
    let text =
        quantum_control_core::bench::format_summary(&serde_json::from_str(&seq.to_json()).unwrap());
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 6, "{text}");
    assert_eq!(lines[0], "bench bring-up pass: stop reason completed");
    assert!(lines[2].starts_with("commission   pass"), "{text}");
    assert!(
        lines[2].ends_with("fine; jog worst wait per bus (us): [525, 480]"),
        "{text}"
    );
    assert_eq!(text.matches("jog worst wait").count(), 1, "{text}");
}

#[test]
fn the_summary_of_a_failed_commission_shows_its_reason_the_skipped_stages_and_legacy_reports_without_waits(
) {
    let failed = summary_of(
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":null,"stages":[{"stage":"bench_check","status":"pass","ms":10.0,"detail":"fine"},{"stage":"commission","status":"fail","ms":600.1,"detail":"bus 0: jog stopped (DeadlineMisses)","jog_worst_wait_us":[6997]},{"stage":"home","status":"skipped","ms":0.0,"detail":"an earlier stage did not pass"}]}"#,
    );
    assert_eq!(
        failed,
        "bench bring-up fail: stop reason none\n\
bench_check  pass         10.0 ms  fine\n\
commission   fail        600.1 ms  bus 0: jog stopped (DeadlineMisses); jog worst wait per bus (us): [6997]\n\
home         skipped       0.0 ms  an earlier stage did not pass\n"
    );
    let legacy = summary_of(
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":null,"stages":[{"stage":"commission","status":"fail","ms":600.1,"detail":"bus 0: jog stopped (DeadlineMisses)"}]}"#,
    );
    assert_eq!(
        legacy,
        "bench bring-up fail: stop reason none\ncommission   fail        600.1 ms  bus 0: jog stopped (DeadlineMisses)\n"
    );
}

fn report(verdict: &str, commission: &str, waits: Option<&str>) -> serde_json::Value {
    let waits = waits.map_or(String::new(), |w| format!(r#", "jog_worst_wait_us": {w}"#));
    let home = if commission == "pass" {
        "pass"
    } else {
        "skipped"
    };
    serde_json::from_str(&format!(
        r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{commission}","ms":600.0,"detail":"d"{waits}}},{{"stage":"home","status":"{home}","ms":300.0,"detail":"d"}}]}}"#
    ))
    .unwrap()
}

#[test]
fn the_diff_names_each_verdict_transition_and_regresses_only_when_something_that_passed_fails() {
    use quantum_control_core::bench::diff_reports;
    let (pass, fail) = (
        report("pass", "pass", Some("[525, 480]")),
        report("fail", "fail", Some("[6997, 558]")),
    );
    let d = diff_reports(&pass, &fail);
    assert_eq!(d["schema"], "control.bench_bringup_diff/1");
    assert_eq!(
        (&d["transition"], &d["regressed"], &d["exit_code"]),
        (
            &serde_json::json!("regressed"),
            &serde_json::json!(true),
            &serde_json::json!(1)
        ),
        "{d}"
    );
    assert_eq!(d["stages"][0]["change"], "regressed");
    assert_eq!(
        d["stages"][1]["change"], "regressed",
        "a stage skipped after an earlier failure no longer passes"
    );
    assert_eq!(
        d["jog_worst_wait_us_delta"][0],
        serde_json::json!({"bus": 0, "before": 525, "after": 6997, "delta": 6472})
    );
    let d = diff_reports(&fail, &pass);
    assert_eq!(
        (&d["transition"], &d["exit_code"]),
        (&serde_json::json!("improved"), &serde_json::json!(0)),
        "{d}"
    );
    let d = diff_reports(&pass, &pass);
    assert_eq!(
        (&d["transition"], &d["exit_code"]),
        (&serde_json::json!("unchanged_pass"), &serde_json::json!(0)),
        "{d}"
    );
    let d = diff_reports(&fail, &fail);
    assert_eq!(
        (&d["transition"], &d["exit_code"]),
        (&serde_json::json!("unchanged_fail"), &serde_json::json!(0)),
        "{d}"
    );
}

#[test]
fn the_diff_regresses_when_a_stage_stops_passing_even_if_the_verdict_still_fails_and_skips_waits_missing_from_either_report(
) {
    use quantum_control_core::bench::{diff_reports, render_diff};
    let before = report("fail", "pass", Some("[525]"));
    let after = report("fail", "fail", None);
    let d = diff_reports(&before, &after);
    assert_eq!(d["transition"], "unchanged_fail");
    assert_eq!(
        (&d["regressed"], &d["exit_code"]),
        (&serde_json::json!(true), &serde_json::json!(1)),
        "{d}"
    );
    assert_eq!(d["jog_worst_wait_us_delta"], serde_json::json!([]));
    let legacy = diff_reports(&report("fail", "fail", None), &report("pass", "pass", None));
    assert_eq!(legacy["jog_worst_wait_us_delta"], serde_json::json!([]));
    let text = render_diff(&legacy);
    assert!(
        text.starts_with("bench bring-up diff: fail -> pass (improved)\n"),
        "{text}"
    );
    assert!(!text.contains("jog worst wait"), "{text}");
    assert!(
        text.ends_with("NOT REGRESSED: nothing that passed before fails now\n"),
        "{text}"
    );
}

#[test]
fn the_trend_counts_runs_and_stages_and_summarizes_jog_waits_ignoring_older_reports() {
    use quantum_control_core::bench::trend_reports;
    let p1 = report("pass", "pass", Some("[525, 480]"));
    let p2 = report("pass", "pass", Some("[540]"));
    let t = trend_reports(&[p1.clone(), p2.clone()]);
    assert_eq!(t["schema"], "control.bench_bringup_trend/1");
    assert_eq!(
        (
            &t["run_count"],
            &t["passed_count"],
            &t["failed_count"],
            &t["pass_rate_pct"],
            &t["all_passed"],
            &t["exit_code"]
        ),
        (
            &serde_json::json!(2),
            &serde_json::json!(2),
            &serde_json::json!(0),
            &serde_json::json!(100.0),
            &serde_json::json!(true),
            &serde_json::json!(0)
        ),
        "{t}"
    );
    let f = report("fail", "fail", Some("[6997, 558]"));
    let legacy = report("fail", "fail", None);
    let t = trend_reports(&[p1, f, legacy, p2]);
    assert_eq!(
        (
            &t["run_count"],
            &t["passed_count"],
            &t["failed_count"],
            &t["pass_rate_pct"],
            &t["latest_verdict"],
            &t["latest_passed"],
            &t["all_passed"],
            &t["exit_code"]
        ),
        (
            &serde_json::json!(4),
            &serde_json::json!(2),
            &serde_json::json!(2),
            &serde_json::json!(50.0),
            &serde_json::json!("pass"),
            &serde_json::json!(true),
            &serde_json::json!(false),
            &serde_json::json!(1)
        ),
        "{t}"
    );
    assert_eq!(
        t["stages"][0],
        serde_json::json!({"stage": "commission", "pass": 2, "fail": 2, "skipped": 0, "median_ms": 600.0, "max_ms": 600.0}),
        "{t}"
    );
    assert_eq!(t["stages"][1]["skipped"], 2, "{t}");
    assert_eq!(
        t["jog_worst_wait_us"][0],
        serde_json::json!({"bus": 0, "samples": 3, "min_us": 525, "max_us": 6997, "latest_us": 540}),
        "{t}"
    );
    assert_eq!(
        t["jog_worst_wait_us"][1],
        serde_json::json!({"bus": 1, "samples": 2, "min_us": 480, "max_us": 558, "latest_us": 558}),
        "{t}"
    );
    let legacy_only = trend_reports(&[report("fail", "fail", None)]);
    assert_eq!(legacy_only["jog_worst_wait_us"], serde_json::json!([]));
    assert_eq!(legacy_only["latest_passed"], false);
}

#[test]
fn the_jog_wait_budget_marks_breaching_buses_and_fails_an_otherwise_passing_trend_but_not_older_reports(
) {
    use quantum_control_core::bench::{apply_jog_wait_budget, render_trend, trend_reports};
    let runs = [
        report("pass", "pass", Some("[525, 480]")),
        report("pass", "pass", Some("[540]")),
    ];
    let met = apply_jog_wait_budget(trend_reports(&runs), 540, &runs);
    assert_eq!(
        (
            &met["max_jog_wait_budget_us"],
            &met["slo_breached"],
            &met["breaching_buses"],
            &met["exit_code"]
        ),
        (
            &serde_json::json!(540),
            &serde_json::json!(false),
            &serde_json::json!([]),
            &serde_json::json!(0)
        ),
        "{met}"
    );
    let breached = apply_jog_wait_budget(trend_reports(&runs), 500, &runs);
    assert_eq!(breached["all_passed"], true);
    assert_eq!(
        (
            &breached["slo_breached"],
            &breached["breaching_buses"],
            &breached["exit_code"]
        ),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "max_us": 540}]),
            &serde_json::json!(1)
        ),
        "{breached}"
    );
    // Both runs' bus 0 waits, 525 and 540, are over 500; bus 1's 480 is not.
    assert_eq!(
        breached["breaching_runs"],
        serde_json::json!([
            {"run": 1, "bus": 0, "wait_us": 525},
            {"run": 2, "bus": 0, "wait_us": 540}
        ]),
        "{breached}"
    );
    assert_eq!(met["breaching_runs"], serde_json::json!([]), "{met}");
    let text = render_trend(&breached);
    assert!(
        text.contains("SLO BREACH: bus 0 jog worst wait max 540 us is over the budget 500 us\n"),
        "{text}"
    );
    assert!(
        text.contains("SLO BREACH: run 1 bus 0 jog worst wait 525 us is over the budget 500 us\n"),
        "{text}"
    );
    let plain = trend_reports(&runs);
    assert!(
        plain.get("max_jog_wait_budget_us").is_none() && plain.get("slo_breached").is_none(),
        "{plain}"
    );
    assert!(
        !render_trend(&plain).contains("SLO"),
        "default trend output is unchanged"
    );
    let legacy = apply_jog_wait_budget(
        trend_reports(&[report("pass", "pass", None)]),
        1,
        &[report("pass", "pass", None)],
    );
    assert_eq!(
        (&legacy["slo_breached"], &legacy["exit_code"]),
        (&serde_json::json!(false), &serde_json::json!(0)),
        "{legacy}"
    );
}

/// The diff jog-wait budget judges the later report's per-bus jog_worst_wait_us: a later wait over the budget fails a diff that did not regress, a wait at the budget passes, and a later report without jog waits cannot breach.
#[test]
fn the_diff_jog_wait_budget_fails_a_later_report_over_budget_even_when_nothing_regressed() {
    use quantum_control_core::bench::{apply_diff_jog_wait_budget, diff_reports, render_diff};
    let slow = report("fail", "fail", Some("[6997]"));
    let quick = report("pass", "pass", Some("[540]"));
    let legacy = report("pass", "pass", None);
    let diff = |b: &serde_json::Value, a: &serde_json::Value, us| {
        apply_diff_jog_wait_budget(diff_reports(b, a), a, us)
    };
    let breached = diff(&slow, &quick, 500);
    assert_eq!(breached["regressed"], false);
    assert_eq!(
        (
            &breached["slo_breached"],
            &breached["breaching_buses"],
            &breached["exit_code"]
        ),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "after_us": 540}]),
            &serde_json::json!(1)
        ),
        "{breached}"
    );
    assert!(render_diff(&breached)
        .ends_with("SLO BREACH: bus 0 jog worst wait 540 us is over the budget 500 us\n"));
    let met = diff(&slow, &quick, 540);
    assert_eq!(
        (&met["slo_breached"], &met["exit_code"]),
        (&serde_json::json!(false), &serde_json::json!(0)),
        "{met}"
    );
    assert!(render_diff(&met).ends_with("jog wait SLO met: no bus exceeded 540 us\n"));
    let older = diff(&quick, &legacy, 1);
    assert_eq!(
        (&older["slo_breached"], &older["exit_code"]),
        (&serde_json::json!(false), &serde_json::json!(0)),
        "{older}"
    );
    let regressed = diff(&quick, &slow, 10000);
    assert_eq!(
        (&regressed["slo_breached"], &regressed["exit_code"]),
        (&serde_json::json!(false), &serde_json::json!(1)),
        "{regressed}"
    );
    let plain = diff_reports(&slow, &quick);
    assert!(
        plain.get("slo_breached").is_none() && !render_diff(&plain).contains("SLO"),
        "{plain}"
    );
}

/// The summary jog-wait budget names each bus whose jog_worst_wait_us is over the budget, passes a wait equal to the budget, and cannot be breached by a report without jog waits.
#[test]
fn the_summary_jog_wait_budget_names_buses_over_the_budget_and_passes_the_boundary() {
    use quantum_control_core::bench::summary_jog_wait_budget;
    let r = report("pass", "pass", Some("[525, 540]"));
    assert_eq!(
        summary_jog_wait_budget(&r, 530),
        (
            true,
            "SLO BREACH: bus 1 jog worst wait 540 us is over the budget 530 us\n".to_string()
        )
    );
    assert_eq!(
        summary_jog_wait_budget(&r, 540),
        (
            false,
            "jog wait SLO met: no bus exceeded 540 us\n".to_string()
        )
    );
    assert!(!summary_jog_wait_budget(&report("pass", "pass", None), 1).0);
}

/// The diff jog-wait delta budget judges each bus's rise in jog_worst_wait_us from before to after: a rise over the budget fails a diff that did not regress, a rise at the budget or a fall passes, and a diff without per-bus deltas cannot breach.
#[test]
fn the_diff_jog_wait_delta_budget_fails_a_rise_over_budget_even_when_nothing_regressed() {
    use quantum_control_core::bench::{apply_diff_jog_wait_delta, diff_reports, render_diff};
    let quick = report("pass", "pass", Some("[500, 400]"));
    let slower = report("pass", "pass", Some("[700, 450]"));
    let legacy = report("pass", "pass", None);
    let diff = |b: &serde_json::Value, a: &serde_json::Value, us| {
        apply_diff_jog_wait_delta(diff_reports(b, a), us)
    };
    let rose = diff(&quick, &slower, 100);
    assert_eq!(rose["regressed"], false);
    assert_eq!(
        (
            &rose["jog_wait_delta_breached"],
            &rose["delta_breaching_buses"],
            &rose["exit_code"]
        ),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "delta": 200}]),
            &serde_json::json!(1)
        ),
        "{rose}"
    );
    assert!(render_diff(&rose).ends_with(
        "JOG WAIT REGRESSION: bus 0 jog worst wait rose +200 us, over the delta budget 100 us\n"
    ));
    for met in [
        diff(&quick, &slower, 200),
        diff(&slower, &quick, 0),
        diff(&legacy, &slower, 0),
    ] {
        assert_eq!(
            (&met["jog_wait_delta_breached"], &met["exit_code"]),
            (&serde_json::json!(false), &serde_json::json!(0)),
            "{met}"
        );
    }
    assert!(render_diff(&diff(&quick, &slower, 200))
        .ends_with("jog wait delta met: no bus rose by more than 200 us\n"));
    assert!(diff_reports(&quick, &slower)
        .get("max_jog_wait_delta_budget_us")
        .is_none());
}

/// The trend jog-wait delta budget judges each bus's rise in jog_worst_wait_us between consecutive recording runs: a rise over the budget fails a trend whose runs all passed, a rise at the budget or a fall passes, runs without jog waits are skipped so the comparison spans them, and a trend without the flag has none of the delta fields.
#[test]
fn the_trend_jog_wait_delta_budget_fails_a_jump_between_consecutive_runs() {
    use quantum_control_core::bench::{apply_trend_jog_wait_delta, render_trend, trend_reports};
    let runs = [
        report("pass", "pass", Some("[500, 400]")),
        report("pass", "pass", None),
        report("pass", "pass", Some("[520, 650]")),
        report("pass", "pass", Some("[450, 640]")),
    ];
    let delta = |us| apply_trend_jog_wait_delta(trend_reports(&runs), us, &runs);
    let jumped = delta(100);
    assert_eq!(jumped["all_passed"], true);
    assert_eq!(
        (
            &jumped["jog_wait_delta_breached"],
            &jumped["delta_breaching_jumps"],
            &jumped["exit_code"]
        ),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"run": 3, "from_run": 1, "bus": 1, "delta_us": 250}]),
            &serde_json::json!(1)
        ),
        "{jumped}"
    );
    assert!(render_trend(&jumped).contains(
        "JOG WAIT REGRESSION: run 3 bus 1 jog worst wait rose +250 us from run 1, over the delta budget 100 us\n"
    ));
    let met = delta(250);
    assert_eq!(
        (
            &met["jog_wait_delta_breached"],
            &met["delta_breaching_jumps"],
            &met["exit_code"]
        ),
        (
            &serde_json::json!(false),
            &serde_json::json!([]),
            &serde_json::json!(0)
        ),
        "{met}"
    );
    assert!(render_trend(&met).contains(
        "jog wait delta met: no bus rose by more than 250 us between consecutive runs\n"
    ));
    assert_eq!(
        delta(0)["delta_breaching_jumps"].as_array().unwrap().len(),
        2
    );
    assert!(trend_reports(&runs)
        .get("max_jog_wait_delta_budget_us")
        .is_none());
}

/// The trend jog-wait drift budget judges each bus's rise in jog_worst_wait_us from its first recording run to its latest: small per-step rises that accumulate past the budget fail a trend whose runs all passed, a rise at the budget or a fall passes, runs without jog waits at either end are skipped, and a trend without the flag has none of the drift fields.
#[test]
fn the_trend_jog_wait_drift_budget_fails_creep_from_the_first_run_to_the_latest() {
    use quantum_control_core::bench::{apply_trend_jog_wait_drift, render_trend, trend_reports};
    let runs = [
        report("pass", "pass", None),
        report("pass", "pass", Some("[500, 400]")),
        report("pass", "pass", Some("[560, 380]")),
        report("pass", "pass", Some("[620, 390]")),
        report("pass", "pass", None),
    ];
    let drift = |us| apply_trend_jog_wait_drift(trend_reports(&runs), us, &runs);
    let crept = drift(100);
    assert_eq!(crept["all_passed"], true);
    assert_eq!(
        (
            &crept["jog_wait_drift_breached"],
            &crept["drift_breaching_buses"],
            &crept["exit_code"]
        ),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "first_run": 2, "first_us": 500, "latest_run": 4, "latest_us": 620, "drift_us": 120}]),
            &serde_json::json!(1)
        ),
        "{crept}"
    );
    assert!(render_trend(&crept).contains(
        "JOG WAIT DRIFT: bus 0 jog worst wait rose +120 us from run 2 (500 us) to run 4 (620 us), over the drift budget 100 us\n"
    ));
    let met = drift(120);
    assert_eq!(
        (
            &met["jog_wait_drift_breached"],
            &met["drift_breaching_buses"],
            &met["exit_code"]
        ),
        (
            &serde_json::json!(false),
            &serde_json::json!([]),
            &serde_json::json!(0)
        ),
        "{met}"
    );
    assert!(render_trend(&met).contains(
        "jog wait drift met: no bus rose by more than 120 us from its first recording run to its latest\n"
    ));
    let single = [report("pass", "pass", Some("[500]"))];
    assert_eq!(
        apply_trend_jog_wait_drift(trend_reports(&single), 0, &single)["exit_code"],
        0
    );
    assert!(trend_reports(&runs)
        .get("max_jog_wait_drift_budget_us")
        .is_none());
}

/// Marking a trend window adds total_runs to the JSON and a "window: last N of M runs" line ahead of the trend header; an unmarked trend prints neither.
#[test]
fn a_marked_trend_window_reports_the_window_and_the_total_runs() {
    use quantum_control_core::bench::{mark_trend_window, render_trend, trend_reports};
    let runs = [
        report("pass", "pass", Some("[500]")),
        report("pass", "pass", Some("[520]")),
    ];
    let plain = trend_reports(&runs);
    assert!(plain.get("total_runs").is_none());
    assert!(render_trend(&plain).starts_with("bench bring-up trend: 2 runs"));
    let marked = mark_trend_window(plain, 5);
    assert_eq!(marked["total_runs"], 5);
    assert!(
        render_trend(&marked).starts_with("window: last 2 of 5 runs\nbench bring-up trend: 2 runs")
    );
}

/// The trend CSV has one header row and one row per run and bus in series order, with the delta from the bus's previous recording run, an empty bus for runs without jog waits, SLO status only under a jog-wait gate, and verdicts quoted when they contain a comma or quote.
#[test]
fn the_trend_csv_lists_each_run_and_bus_with_deltas_and_slo_status() {
    use quantum_control_core::bench::{
        apply_jog_wait_budget, apply_trend_jog_wait_delta, apply_trend_jog_wait_drift, trend_csv,
        trend_reports,
    };
    let runs = [
        report("pass", "pass", Some("[500, 400]")),
        report("pass", "pass", None),
        report("fail", "fail", Some("[520, 700]")),
        report("pass", "pass", Some("[480, 760]")),
    ];
    let plain = trend_csv(&runs, &trend_reports(&runs), None);
    assert_eq!(
        plain,
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n\
         1,pass,0,500,,\n\
         1,pass,1,400,,\n\
         2,pass,,,,\n\
         3,fail,0,520,20,\n\
         3,fail,1,700,300,\n\
         4,pass,0,480,-40,\n\
         4,pass,1,760,60,\n"
    );
    let t = trend_reports(&runs);
    let t = apply_jog_wait_budget(t, 750, &runs);
    let t = apply_trend_jog_wait_delta(t, 100, &runs);
    let t = apply_trend_jog_wait_drift(t, 300, &runs);
    assert_eq!(
        trend_csv(&runs, &t, None),
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n\
         1,pass,0,500,,ok\n\
         1,pass,1,400,,ok\n\
         2,pass,,,,ok\n\
         3,fail,0,520,20,ok\n\
         3,fail,1,700,300,delta_breach\n\
         4,pass,0,480,-40,ok\n\
         4,pass,1,760,60,over_budget;drift_breach\n"
    );
    let mut odd = report("pass", "pass", Some("[1]"));
    odd["verdict"] = serde_json::json!(r#"a,"b"#);
    let odd = [odd];
    assert!(trend_csv(&odd, &trend_reports(&odd), None).contains("1,\"a,\"\"b\",0,1,,\n"));
}

/// A --trend --bus selector is a bus index or an interface name that a "bus N (iface)" detail ties to an index, and filtering a gated trend to one bus drops the other buses' samples and breaches, recomputes the breached flags and exit code, and leaves bus numbers unchanged.
#[test]
fn a_trend_bus_filter_isolates_one_bus_and_its_slo_breaches() {
    use quantum_control_core::bench::{
        apply_jog_wait_budget, filter_trend_bus, render_trend, trend_bus_index, trend_csv,
        trend_reports,
    };
    let mut a = report("pass", "pass", Some("[500, 900]"));
    a["stages"][0]["detail"] = serde_json::json!("bus 0: fine; bus 1 (can1): fine");
    let b = report("pass", "pass", Some("[520, 950]"));
    let runs = [a, b];
    assert_eq!(trend_bus_index(&runs, "1"), Some(1));
    assert_eq!(trend_bus_index(&runs, "can1"), Some(1));
    assert_eq!(trend_bus_index(&runs, "can7"), None);
    let gated = apply_jog_wait_budget(trend_reports(&runs), 600, &runs);
    assert_eq!(gated["exit_code"], 1);
    let bus0 = filter_trend_bus(gated.clone(), 0);
    assert_eq!(
        (
            &bus0["slo_breached"],
            &bus0["breaching_buses"],
            &bus0["exit_code"]
        ),
        (
            &serde_json::json!(false),
            &serde_json::json!([]),
            &serde_json::json!(0)
        ),
        "{bus0}"
    );
    assert_eq!(
        bus0["jog_worst_wait_us"],
        serde_json::json!([{"bus": 0, "samples": 2, "min_us": 500, "max_us": 520, "latest_us": 520}])
    );
    assert!(
        !render_trend(&bus0).contains("bus 1"),
        "{}",
        render_trend(&bus0)
    );
    let bus1 = filter_trend_bus(gated.clone(), 1);
    assert_eq!(
        (&bus1["slo_breached"], &bus1["exit_code"]),
        (&serde_json::json!(true), &serde_json::json!(1))
    );
    assert_eq!(
        trend_csv(&runs, &bus1, Some(1)),
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n1,pass,1,900,,over_budget\n2,pass,1,950,50,over_budget\n"
    );
}

/// Filtering a gated diff to one bus drops the other buses' jog-wait deltas and breaches, recomputes the breached flags and exit code, and leaves bus numbers and the verdict regression unchanged.
#[test]
fn a_diff_bus_filter_isolates_one_bus_and_its_jog_wait_breaches() {
    use quantum_control_core::bench::{
        apply_diff_jog_wait_budget, apply_diff_jog_wait_delta, diff_reports, filter_diff_bus,
        render_diff,
    };
    let before = report("pass", "pass", Some("[500, 400]"));
    let after = report("pass", "pass", Some("[520, 700]"));
    let d = diff_reports(&before, &after);
    let d = apply_diff_jog_wait_budget(d, &after, 600);
    let d = apply_diff_jog_wait_delta(d, 100);
    assert_eq!(d["exit_code"], 1);
    let bus0 = filter_diff_bus(d.clone(), 0);
    assert_eq!(
        (
            &bus0["slo_breached"],
            &bus0["jog_wait_delta_breached"],
            &bus0["exit_code"]
        ),
        (
            &serde_json::json!(false),
            &serde_json::json!(false),
            &serde_json::json!(0)
        ),
        "{bus0}"
    );
    assert_eq!(
        bus0["jog_worst_wait_us_delta"],
        serde_json::json!([{"bus": 0, "before": 500, "after": 520, "delta": 20}])
    );
    assert!(
        !render_diff(&bus0).contains("bus 1"),
        "{}",
        render_diff(&bus0)
    );
    let bus1 = filter_diff_bus(d, 1);
    assert_eq!(bus1["exit_code"], 1);
    let failed = filter_diff_bus(
        diff_reports(&before, &report("fail", "fail", Some("[1, 1]"))),
        0,
    );
    assert_eq!(failed["exit_code"], 1, "a verdict regression still fails");
}

/// A bench bring-up report records its buses' CAN interfaces as the optional bus_ifaces only when set, so a report without them is byte-identical to one written before the field existed; --trend/--diff --bus resolves an interface name from bus_ifaces first, then from the legacy "bus N (iface)" stage details.
#[test]
fn bus_ifaces_are_optional_in_the_report_and_resolve_trend_bus_names_before_legacy_details() {
    use quantum_control_core::bench::{trend_bus_index, Sequence};
    let mut seq = Sequence::new();
    let bare = seq.to_json();
    assert!(
        bare.ends_with("]}") && !bare.contains("bus_ifaces"),
        "{bare}"
    );
    seq.set_bus_ifaces(vec!["vcan0".into(), "vcan1".into()]);
    let named = seq.to_json();
    assert_eq!(
        named,
        format!(
            r#"{},"bus_ifaces":["vcan0","vcan1"]}}"#,
            &bare[..bare.len() - 1]
        )
    );
    let parse = |s: &str| serde_json::from_str::<serde_json::Value>(s).unwrap();
    assert_eq!(
        parse(&named)["bus_ifaces"],
        serde_json::json!(["vcan0", "vcan1"])
    );

    let passing = parse(
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[500,520]}],"bus_ifaces":["vcan0","vcan1"]}"#,
    );
    let legacy = parse(
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"bench_check","status":"fail","ms":10.0,"detail":"bus 1 (can1): no heartbeat"}]}"#,
    );
    assert_eq!(
        trend_bus_index(std::slice::from_ref(&passing), "vcan1"),
        Some(1)
    );
    assert_eq!(
        trend_bus_index(std::slice::from_ref(&passing), "vcan0"),
        Some(0)
    );
    assert_eq!(
        trend_bus_index(std::slice::from_ref(&passing), "can9"),
        None
    );
    assert_eq!(
        trend_bus_index(std::slice::from_ref(&passing), "1"),
        Some(1)
    );
    assert_eq!(
        trend_bus_index(std::slice::from_ref(&legacy), "can1"),
        Some(1)
    );
    assert_eq!(
        trend_bus_index(&[passing.clone(), legacy.clone()], "can1"),
        Some(1)
    );
    // bus_ifaces wins over a legacy detail that names the same interface on another bus.
    let conflicting = parse(
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"bench_check","status":"fail","ms":10.0,"detail":"bus 0 (can1): x"}],"bus_ifaces":["vcan0","can1"]}"#,
    );
    assert_eq!(trend_bus_index(&[conflicting], "can1"), Some(1));
}

/// The diff CSV lists one row per bus with the before and after verdicts and the transition, marks each bus's budget and delta breaches in slo only when a gate ran, follows the --bus filter, and writes one row with empty bus columns when neither report recorded jog waits.
#[test]
fn the_diff_csv_lists_each_bus_delta_and_its_slo_breaches() {
    use quantum_control_core::bench::{
        apply_diff_jog_wait_budget, apply_diff_jog_wait_delta, diff_csv, diff_reports,
        filter_diff_bus,
    };
    let before = report("pass", "pass", Some("[500, 400]"));
    let after = report("pass", "pass", Some("[520, 700]"));
    let d = diff_reports(&before, &after);
    assert_eq!(
        diff_csv(&d),
        "before_verdict,after_verdict,transition,bus,before_us,after_us,delta_us,slo\n\
         pass,pass,unchanged_pass,0,500,520,20,\n\
         pass,pass,unchanged_pass,1,400,700,300,\n"
    );
    let gated = apply_diff_jog_wait_delta(apply_diff_jog_wait_budget(d.clone(), &after, 600), 100);
    assert_eq!(
        diff_csv(&gated),
        "before_verdict,after_verdict,transition,bus,before_us,after_us,delta_us,slo\n\
         pass,pass,unchanged_pass,0,500,520,20,ok\n\
         pass,pass,unchanged_pass,1,400,700,300,over_budget;delta_breach\n"
    );
    assert_eq!(
        diff_csv(&filter_diff_bus(gated, 0)),
        "before_verdict,after_verdict,transition,bus,before_us,after_us,delta_us,slo\n\
         pass,pass,unchanged_pass,0,500,520,20,ok\n"
    );
    let failed = diff_reports(&before, &report("fail", "fail", Some("[500, 400]")));
    assert!(diff_csv(&failed).contains("\npass,fail,regressed,0,500,500,0,\n"));
    let no_waits = diff_reports(&report("pass", "pass", None), &report("pass", "pass", None));
    assert_eq!(
        diff_csv(&no_waits),
        "before_verdict,after_verdict,transition,bus,before_us,after_us,delta_us,slo\n\
         pass,pass,unchanged_pass,,,,\n"
    );
}

/// write_atomic replaces a file's contents completely, leaves no temporary sibling behind, overwrites an existing file, and fails without creating anything when the parent directory does not exist.
#[test]
fn write_atomic_replaces_the_file_and_refuses_a_missing_parent_directory() {
    use quantum_control_core::bench::write_atomic;
    let dir = std::env::temp_dir().join(format!("qrcl_write_atomic_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("out.txt");
    let p = path.to_str().unwrap();
    write_atomic(p, "first,longer content\n").unwrap();
    assert_eq!(
        std::fs::read_to_string(&path).unwrap(),
        "first,longer content\n"
    );
    write_atomic(p, "second\n").unwrap();
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "second\n");
    let names: Vec<String> = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    assert_eq!(names, ["out.txt"]);
    let missing = dir.join("nope").join("out.txt");
    let err = write_atomic(missing.to_str().unwrap(), "x").unwrap_err();
    assert!(err.contains("does not exist"), "{err}");
    assert!(!dir.join("nope").exists());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// summary_json renders one report as control.bench_bringup_summary/1 with its verdict, stop reason, stages, jog waits and bus_ifaces when present, exits 1 unless the verdict is pass, and with a budget adds the budget, slo_breached and each breaching bus, a breach setting exit_code 1.
#[test]
fn the_summary_json_carries_the_report_fields_and_the_jog_wait_budget_status() {
    use quantum_control_core::bench::summary_json;
    let pass = report("pass", "pass", Some("[500, 700]"));
    let s = summary_json(&pass, None);
    assert_eq!(s["schema"], "control.bench_bringup_summary/1");
    assert_eq!(s["verdict"], "pass");
    assert_eq!(s["jog_worst_wait_us"], serde_json::json!([500, 700]));
    assert_eq!(s["stages"][0]["stage"], "commission");
    assert_eq!(s["exit_code"], 0);
    assert!(s.get("bus_ifaces").is_none() && s.get("max_jog_wait_budget_us").is_none());
    let met = summary_json(&pass, Some(700));
    assert_eq!(
        (
            &met["slo_breached"],
            &met["breaching_buses"],
            &met["exit_code"]
        ),
        (
            &serde_json::json!(false),
            &serde_json::json!([]),
            &serde_json::json!(0)
        )
    );
    let breached = summary_json(&pass, Some(600));
    assert_eq!(breached["max_jog_wait_budget_us"], 600);
    assert_eq!(
        breached["breaching_buses"],
        serde_json::json!([{"bus": 1, "wait_us": 700}])
    );
    assert_eq!(breached["exit_code"], 1);
    let failed = summary_json(&report("fail", "fail", None), Some(600));
    assert_eq!(failed["exit_code"], 1);
    assert_eq!(failed["slo_breached"], false);
    assert!(failed.get("jog_worst_wait_us").is_none());
}

/// summary_csv writes one row per bus with the file, verdict and stop reason, one row with empty bus columns for a report without jog waits, marks over_budget only with a budget, and RFC 4180 escapes cells containing commas or quotes.
#[test]
fn the_summary_csv_lists_each_bus_jog_wait_and_its_budget_status() {
    use quantum_control_core::bench::summary_csv;
    let pass = report("pass", "pass", Some("[500, 700]"));
    let rows = vec![("01.json".to_string(), pass.clone())];
    assert_eq!(
        summary_csv(&rows, None),
        "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n01.json,pass,,0,500,\n01.json,pass,,1,700,\n"
    );
    assert_eq!(
        summary_csv(&rows, Some(600)),
        "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n01.json,pass,,0,500,ok\n01.json,pass,,1,700,over_budget\n"
    );
    let none = vec![("n.json".to_string(), report("fail", "fail", None))];
    assert_eq!(
        summary_csv(&none, Some(600)),
        "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\nn.json,fail,,,,ok\n"
    );
    let mut odd = pass.clone();
    odd["stop_reason"] = serde_json::json!("operator, \"stop\"");
    assert!(summary_csv(&[("a,b.json".to_string(), odd)], None)
        .contains("\n\"a,b.json\",pass,\"operator, \"\"stop\"\"\",0,500,\n"));
}

/// With --bus, the text, JSON and CSV summaries and the summary jog-wait budget show and judge only the selected bus, keeping its bus number, while a summary without --bus is unchanged.
#[test]
fn the_summary_bus_filter_keeps_only_the_selected_bus() {
    use quantum_control_core::bench::{
        format_summary, format_summary_bus, summary_csv, summary_csv_bus, summary_jog_wait_budget,
        summary_jog_wait_budget_bus, summary_json, summary_json_bus,
    };
    let r = report("pass", "pass", Some("[500, 700]"));
    assert_eq!(format_summary_bus(&r, None), format_summary(&r));
    let text = format_summary_bus(&r, Some(1));
    assert!(
        text.contains("; jog worst wait bus 1 (us): [700]"),
        "{text}"
    );
    assert!(!text.contains("500"), "{text}");
    assert_eq!(
        summary_json_bus(&r, Some(600), None),
        summary_json(&r, Some(600))
    );
    let j = summary_json_bus(&r, Some(600), Some(0));
    assert_eq!(
        j["jog_worst_wait_us"],
        serde_json::json!([{"bus": 0, "jog_worst_wait_us": 500}])
    );
    assert_eq!(j["breaching_buses"], serde_json::json!([]));
    assert_eq!(j["exit_code"], 0);
    let j1 = summary_json_bus(&r, Some(600), Some(1));
    assert_eq!(
        j1["breaching_buses"],
        serde_json::json!([{"bus": 1, "wait_us": 700}])
    );
    assert_eq!(j1["exit_code"], 1);
    assert_eq!(
        summary_jog_wait_budget_bus(&r, 600, None),
        summary_jog_wait_budget(&r, 600)
    );
    assert!(!summary_jog_wait_budget_bus(&r, 600, Some(0)).0);
    assert!(summary_jog_wait_budget_bus(&r, 600, Some(1)).0);
    let rows = vec![("01.json".to_string(), r.clone())];
    assert_eq!(summary_csv_bus(&rows, None, None), summary_csv(&rows, None));
    assert_eq!(
        summary_csv_bus(&rows, Some(600), Some(1)),
        "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n01.json,pass,,1,700,over_budget\n"
    );
}
