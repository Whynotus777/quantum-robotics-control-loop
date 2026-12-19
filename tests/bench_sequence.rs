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
