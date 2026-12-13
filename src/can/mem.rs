//! In-memory frame buses where every endpoint sees what the others on its bus send, so CAN drivers and the loop are tested end to end, across one bus or several, with no hardware or kernel support.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use super::bus_load::BusMeter;
use super::{poll_many, Arrival, Frame, FrameBus};
use crate::traits::IoError;

/// Frames a node buffers before dropping its oldest, like a kernel socket buffer, so an endpoint that never reads cannot grow without bound.
const QUEUE_LIMIT: usize = 1024;
// Queues are allocated at that size up front, so sending never allocates.

/// One endpoint's receive queue and the bus it sits on; each frame carries its send order across the whole hub and the instant it was sent, which is when it arrives.
struct Queue {
    bus: usize,
    frames: VecDeque<(u64, Frame, Instant)>,
}

/// Everything the hub's mutex guards.
#[derive(Default)]
struct Hub {
    queues: Vec<Queue>,
    /// Wakes the readers of one bus, so a frame on a bus disturbs only the threads that listen to it.
    bus_wake: Vec<Arc<Condvar>>,
}

struct Shared {
    hub: Mutex<Hub>,
    /// Wakes readers that wait on several buses at once, counted in `multi_readers` so sends skip it when nobody does.
    any_wake: Condvar,
    multi_readers: AtomicUsize,
    /// Frames sent so far, to order arrivals across buses.
    sent: AtomicU64,
    meters: Vec<Arc<BusMeter>>,
}

/// One participant on a bus of a [`MemHub`]; like a CAN node it never receives its own frames.
pub struct MemBus {
    shared: Arc<Shared>,
    wake: Arc<Condvar>,
    me: usize,
    bus: usize,
}

pub struct MemHub(Arc<Shared>);

impl Default for MemHub {
    fn default() -> Self {
        Self::with_meters(Vec::new())
    }
}

impl MemHub {
    pub fn new() -> Self {
        Self::default()
    }

    /// A one-bus hub that records every frame sent into `meter` (an exact bit count per frame, so sending costs a little CPU).
    pub fn metered(meter: Arc<BusMeter>) -> Self {
        Self::with_meters(vec![meter])
    }

    /// A hub with one bus per meter (bus `i` records into `meters[i]`), or a single unmetered bus when there are none.
    pub fn with_meters(meters: Vec<Arc<BusMeter>>) -> Self {
        Self(Arc::new(Shared {
            hub: Mutex::default(),
            any_wake: Condvar::new(),
            multi_readers: AtomicUsize::new(0),
            sent: AtomicU64::new(0),
            meters,
        }))
    }

    /// An endpoint on bus 0.
    pub fn endpoint(&self) -> MemBus {
        self.endpoint_on(0)
    }

    /// An endpoint on bus `bus`; buses are isolated from each other, as separate CAN interfaces are.
    pub fn endpoint_on(&self, bus: usize) -> MemBus {
        let mut hub = self.0.hub.lock().expect("hub");
        if hub.bus_wake.len() <= bus {
            hub.bus_wake.resize_with(bus + 1, Arc::default);
        }
        hub.queues.push(Queue {
            bus,
            frames: VecDeque::with_capacity(QUEUE_LIMIT),
        });
        MemBus {
            shared: self.0.clone(),
            wake: hub.bus_wake[bus].clone(),
            me: hub.queues.len() - 1,
            bus,
        }
    }
}

const POISONED: IoError = IoError {
    kind: "mem bus poisoned",
};

impl FrameBus for MemBus {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        if let Some(meter) = self.shared.meters.get(self.bus) {
            meter.record(frame);
        }
        let mut hub = self.shared.hub.lock().map_err(|_| POISONED)?;
        let (order, at) = (self.shared.sent.fetch_add(1, Relaxed), Instant::now());
        for (i, q) in hub.queues.iter_mut().enumerate() {
            if i != self.me && q.bus == self.bus {
                if q.frames.len() == QUEUE_LIMIT {
                    q.frames.pop_front();
                }
                q.frames.push_back((order, *frame, at));
            }
        }
        self.wake.notify_all();
        if self.shared.multi_readers.load(Relaxed) > 0 {
            self.shared.any_wake.notify_all();
        }
        Ok(())
    }

    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        let hub = self.shared.hub.lock().map_err(|_| POISONED)?;
        let (mut hub, _) = self
            .wake
            .wait_timeout_while(hub, timeout, |h| h.queues[self.me].frames.is_empty())
            .map_err(|_| POISONED)?;
        Ok(hub.queues[self.me]
            .frames
            .pop_front()
            .map(|(_, f, at)| (f, at)))
    }

    /// One condvar wait for all of `buses` when they share a hub, returning frames in the order they were sent.
    fn recv_many_stamped(
        buses: &mut [Self],
        timeout: Duration,
    ) -> Result<Option<Arrival>, IoError> {
        match buses {
            [] => return Ok(None),
            [only] => {
                return Ok(only.recv_stamped(timeout)?.map(|(frame, at)| Arrival {
                    frame,
                    at,
                    bus: 0,
                }))
            }
            _ => {}
        }
        let shared = buses[0].shared.clone();
        if buses.iter().any(|b| !Arc::ptr_eq(&b.shared, &shared)) {
            return poll_many(buses, timeout);
        }
        shared.multi_readers.fetch_add(1, Relaxed);
        let waited = shared.hub.lock().map_err(|_| POISONED).and_then(|hub| {
            shared
                .any_wake
                .wait_timeout_while(hub, timeout, |h| {
                    buses.iter().all(|b| h.queues[b.me].frames.is_empty())
                })
                .map_err(|_| POISONED)
        });
        shared.multi_readers.fetch_sub(1, Relaxed);
        let (mut hub, _) = waited?;
        // The oldest waiting frame of any bus, so one bus's backlog cannot hold back the others' feedback.
        let oldest = buses
            .iter()
            .enumerate()
            .filter_map(|(i, b)| Some((hub.queues[b.me].frames.front()?.0, i)))
            .min();
        Ok(oldest.and_then(|(_, bus)| {
            let (_, frame, at) = hub.queues[buses[bus].me].frames.pop_front()?;
            Some(Arrival { frame, at, bus })
        }))
    }
}
