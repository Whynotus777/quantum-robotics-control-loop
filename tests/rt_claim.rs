//! A thread that ends releases the process's one CPU pin, so each later loop thread (the next commissioning jog, the next stage) is pinned like the first. Needs SCHED_FIFO (a refused one pins nothing), so scripts/run_vcan.sh runs it with the real-time limits raised.
use quantum_control_core::rt;

#[test]
#[ignore = "needs SCHED_FIFO; run by scripts/run_vcan.sh"]
fn a_finished_thread_hands_the_cpu_pin_to_the_next_one() {
    let ask = || std::thread::spawn(rt::enter_once).join().unwrap();
    let (first, second, third) = (ask(), ask(), ask());
    assert!(first.fifo.is_ok(), "SCHED_FIFO was refused: {first:?}");
    assert!(first.config.cpu.is_some(), "the first thread took no CPU");
    assert_eq!(
        first.config.cpu, second.config.cpu,
        "the second thread is pinned like the first"
    );
    assert_eq!(first.config.cpu, third.config.cpu, "and so is the third");
}
