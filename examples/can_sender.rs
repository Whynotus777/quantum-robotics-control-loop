//! A test-only traffic source for bench_check's vcan test: sends one frame with the given id every given milliseconds on an interface for a number of seconds, so the check has feedback arriving at a known period.

use std::time::{Duration, Instant};

use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Frame, FrameBus};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (iface, id, ms, secs) = match a.as_slice() {
        [_, iface, id, ms, secs] => (
            iface.clone(),
            u32::from_str_radix(id.trim_start_matches("0x"), 16).expect("id"),
            ms.parse::<u64>().expect("period ms"),
            secs.parse::<u64>().expect("seconds"),
        ),
        _ => {
            eprintln!("usage: can_sender IFACE ID_HEX PERIOD_MS SECONDS");
            std::process::exit(2);
        }
    };
    let mut bus = SocketBus::open(&iface, &[RxFilter { id: 0, mask: 0 }]).expect("open");
    let frame = Frame {
        id,
        len: 8,
        data: [0; 8],
        extended: false,
    };
    let (end, mut next) = (Instant::now() + Duration::from_secs(secs), Instant::now());
    while Instant::now() < end {
        bus.send(&frame).expect("send");
        next += Duration::from_millis(ms);
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
}
