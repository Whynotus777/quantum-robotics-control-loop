//! In-memory frame bus where every endpoint sees what the others send, so CAN drivers and the loop are tested end to end with no hardware or kernel support.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use super::bus_load::BusMeter;
use super::{Frame, FrameBus};
use crate::traits::IoError;

/// Frames a node buffers before dropping its oldest, like a kernel socket buffer, so an endpoint that never reads cannot grow without bound.
const QUEUE_LIMIT: usize = 1024;
// Queues are allocated at that size up front, so sending never allocates.

struct Shared {
    queues: Mutex<Vec<VecDeque<Frame>>>,
    wake: Condvar,
    meter: Option<Arc<BusMeter>>,
}

/// One participant on a [`MemHub`]; like a CAN node it never receives its own frames.
pub struct MemBus {
    hub: Arc<Shared>,
    me: usize,
}

pub struct MemHub(Arc<Shared>);

impl Default for MemHub {
    fn default() -> Self {
        Self::with_meter(None)
    }
}

impl MemHub {
    pub fn new() -> Self {
        Self::default()
    }

    /// A hub that records every frame sent into `meter` (an exact bit count per frame, so sending costs a little CPU).
    pub fn metered(meter: Arc<BusMeter>) -> Self {
        Self::with_meter(Some(meter))
    }

    fn with_meter(meter: Option<Arc<BusMeter>>) -> Self {
        Self(Arc::new(Shared {
            queues: Mutex::default(),
            wake: Condvar::new(),
            meter,
        }))
    }

    pub fn endpoint(&self) -> MemBus {
        let mut queues = self.0.queues.lock().expect("hub");
        queues.push(VecDeque::with_capacity(QUEUE_LIMIT));
        MemBus {
            hub: self.0.clone(),
            me: queues.len() - 1,
        }
    }
}

const POISONED: IoError = IoError {
    kind: "mem bus poisoned",
};

impl FrameBus for MemBus {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        if let Some(meter) = &self.hub.meter {
            meter.record(frame);
        }
        let mut queues = self.hub.queues.lock().map_err(|_| POISONED)?;
        for (i, q) in queues.iter_mut().enumerate() {
            if i != self.me {
                if q.len() == QUEUE_LIMIT {
                    q.pop_front();
                }
                q.push_back(*frame);
            }
        }
        self.hub.wake.notify_all();
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, IoError> {
        let queues = self.hub.queues.lock().map_err(|_| POISONED)?;
        let (mut queues, _) = self
            .hub
            .wake
            .wait_timeout_while(queues, timeout, |qs| qs[self.me].is_empty())
            .map_err(|_| POISONED)?;
        Ok(queues[self.me].pop_front())
    }
}
