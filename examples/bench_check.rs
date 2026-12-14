//! Bench bring-up check: on a real CAN interface it measures how often each frame id arrives, this host's send, receive and compute cost and its timer-wake lateness on the loop's CPU, and fails naming every assumption the control code makes (named feedback ids no slower than 10 ms, send plus compute inside the read budget's headroom, under 0.1% of wakes over 200 us late, SCHED_FIFO granted) that this machine does not meet.
//!
//! Usage: bench_check --can can0 [--feedback 0x281,0x282] [--timing enforce|report]. Nothing is transmitted on the interface: the host costs are measured on a socketpair that carries the same can_frame bytes through the same write, ppoll and read path (a real controller's driver adds its own queueing, which only the bus can show). 'report' prints the timing assumptions without failing on them, for a host that is not the bench.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Frame, FrameBus};
use quantum_control_core::read_budget::{READ_SHARE, SLOWEST_FEEDBACK, WAKE_MARGIN};
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::{phase, rt, run_loop, LoopConfig, PdController, StopFlag, Watchdog};

const LISTEN: Duration = Duration::from_secs(2);
/// The share of wakes allowed past WAKE_MARGIN: the read budget was derived from 99.97% of CI wakes being under 200 us late.
const LATE_SHARE: f64 = 0.001;

/// Receives from the stand-in bus each cycle, as the loop's sensor does.
struct Rx<B>(B, u64);

impl<B: FrameBus> SensorInput<1> for Rx<B> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let _ = self.0.recv_stamped(Duration::from_micros(250))?;
        self.1 += 1;
        Ok(Sample {
            values: [0.0],
            velocities: [0.0],
            captured_at: Instant::now(),
            sequence: self.1,
            torques: [0.0],
        })
    }
}

/// Sends one frame to the stand-in bus each cycle, as the loop's motor does.
struct Tx<B>(B);

impl<B: FrameBus> MotorOutput<1> for Tx<B> {
    fn write(&mut self, _: &[f64; 1]) -> Result<(), IoError> {
        self.0.send(&Frame {
            id: 0x7FF,
            len: 8,
            data: [0; 8],
            extended: false,
        })
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        Ok(())
    }
}

/// Every id heard in LISTEN with its frame count and median gap.
fn listen(iface: &str) -> Result<BTreeMap<u32, (usize, Duration)>, String> {
    let mut bus = SocketBus::open(iface, &[RxFilter { id: 0, mask: 0 }])
        .map_err(|e| format!("cannot open {iface}: {e}"))?;
    let mut seen: BTreeMap<u32, (Option<Instant>, Vec<Duration>)> = BTreeMap::new();
    let end = Instant::now() + LISTEN;
    while Instant::now() < end {
        if let Some((frame, at)) = bus
            .recv_stamped(Duration::from_millis(50))
            .map_err(|e| e.kind.to_string())?
        {
            let (last, gaps) = seen.entry(frame.id).or_default();
            gaps.extend(last.map(|l| at.saturating_duration_since(l)));
            *last = Some(at);
        }
    }
    Ok(seen
        .into_iter()
        .map(|(id, (_, mut gaps))| {
            gaps.sort_unstable();
            (
                id,
                (
                    gaps.len() + 1,
                    gaps.get(gaps.len() / 2).copied().unwrap_or_default(),
                ),
            )
        })
        .collect())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let Some(iface) = flag("--can") else {
        eprintln!(
            "usage: bench_check --can IFACE [--feedback 0x281,0x282] [--timing enforce|report]"
        );
        std::process::exit(2);
    };
    let enforce = flag("--timing").as_deref() != Some("report");
    let named: Vec<u32> = flag("--feedback")
        .iter()
        .flat_map(|l| l.split(','))
        .filter_map(|t| u32::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok())
        .collect();
    let (mut failed, mut noted) = (Vec::new(), Vec::new());

    println!("bus {iface}, listening {} s:", LISTEN.as_secs());
    let heard = listen(&iface).unwrap_or_else(|e| {
        eprintln!("FAIL: {e}");
        std::process::exit(1)
    });
    if heard.is_empty() {
        failed.push(format!(
            "no frame on {iface} in {} s: drives off, wrong interface or bitrate",
            LISTEN.as_secs()
        ));
    }
    for (id, (n, gap)) in &heard {
        println!(
            "  id 0x{id:03X}: {n} frames, median period {:.2} ms",
            gap.as_secs_f64() * 1e3
        );
    }
    for id in &named {
        match heard.get(id) {
            None => failed.push(format!("feedback id 0x{id:03X} never arrived")),
            Some((_, gap)) if *gap > SLOWEST_FEEDBACK => failed.push(format!(
                "feedback id 0x{id:03X} reports every {:.1} ms; the jog's stale limit assumes at most {} ms",
                gap.as_secs_f64() * 1e3,
                SLOWEST_FEEDBACK.as_millis()
            )),
            _ => {}
        }
    }

    // Three seconds of a 1 kHz loop on the loop's CPU: wake lateness, and the send, receive and compute time of each cycle.
    let (tx, rx) = SocketBus::pair().expect("socketpair");
    phase::reset();
    let cfg = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_secs(3),
        ..Default::default()
    };
    let (report, ..) = run_loop(
        &cfg,
        &mut Rx(rx, 0),
        &mut Tx(tx),
        &mut PdController::<1>::uniform(1.0, 0.1),
        &mut Watchdog::new(Default::default()),
        &mut |_| [0.0],
        &StopFlag::new(),
    );
    let (s, ph, rt) = (&report.summary, phase::summary(), rt::enter_once());
    let allowance_us = (1.0 - READ_SHARE) * 1e6 / cfg.hz - WAKE_MARGIN.as_secs_f64() * 1e6;
    let host_us = (ph.max_us("send") + ph.max_us("compute")) as f64;
    let late: u64 = s.lateness[3..].iter().sum();
    let share = late as f64 / s.cycles.max(1) as f64;
    println!(
        "host, {} cycles at 1 kHz, loop CPU {:?}: send max {} us, recv max {} us, compute max {} us, SCHED_FIFO {}",
        s.cycles, rt.config.cpu, ph.max_us("send"), ph.max_us("recv"), ph.max_us("compute"), if rt.fifo.is_ok() { "granted" } else { "refused" }
    );
    println!(
        "wake lateness us: p99 {:.0}, p99.9 {:.0}, max {:.0}; margin {} us; {late} of {} wakes over it ({:.3}%); fails at more than {:.1}% (tested with --timing {})",
        s.jitter_p99_us, s.jitter_p999_us, s.wake_max_all_us, WAKE_MARGIN.as_micros(), s.cycles, share * 100.0, LATE_SHARE * 100.0, if enforce { "enforce" } else { "report" }
    );
    let timing = if enforce { &mut failed } else { &mut noted };
    if rt.fifo.is_err() {
        timing.push("SCHED_FIFO was not granted: the loop would run at normal priority".into());
    }
    if host_us > allowance_us {
        timing.push(format!("send plus compute is {host_us:.0} us, over the {allowance_us:.0} us the read budget leaves (period x {:.2} less {} us wake margin)", 1.0 - READ_SHARE, WAKE_MARGIN.as_micros()));
    }
    if share > LATE_SHARE {
        timing.push(format!(
            "{:.3}% of wakes are over {} us late; the read budget assumes under {:.1}%",
            share * 100.0,
            WAKE_MARGIN.as_micros(),
            LATE_SHARE * 100.0
        ));
    }
    for n in &noted {
        println!("NOTE (not enforced): {n}");
    }
    if failed.is_empty() {
        println!("PASS");
    } else {
        failed.iter().for_each(|f| eprintln!("FAIL: {f}"));
        std::process::exit(1);
    }
}
