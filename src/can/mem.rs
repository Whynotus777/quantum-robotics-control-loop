//! In-memory frame bus where every endpoint sees what the others send, so CAN drivers and the loop are tested end to end with no hardware or kernel support.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use super::{Frame, FrameBus};
use crate::traits::IoError;

/// Frames a node buffers before dropping its oldest, like a kernel socket buffer, so an endpoint that never reads cannot grow without bound.
const QUEUE_LIMIT: usize = 1024;
// Queues are allocated at that size up front, so sending never allocates.

type Queues = (Mutex<Vec<VecDeque<Frame>>>, Condvar);

/// One participant on a [`MemHub`]; like a CAN node it never receives its own frames.
pub struct MemBus {
    hub: Arc<Queues>,
    me: usize,
}

#[derive(Default)]
pub struct MemHub(Arc<Queues>);

impl MemHub {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn endpoint(&self) -> MemBus {
        let mut queues = self.0 .0.lock().expect("hub");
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
        let mut queues = self.hub.0.lock().map_err(|_| POISONED)?;
        for (i, q) in queues.iter_mut().enumerate() {
            if i != self.me {
                if q.len() == QUEUE_LIMIT {
                    q.pop_front();
                }
                q.push_back(*frame);
            }
        }
        self.hub.1.notify_all();
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, IoError> {
        let queues = self.hub.0.lock().map_err(|_| POISONED)?;
        let (mut queues, _) = self
            .hub
            .1
            .wait_timeout_while(queues, timeout, |qs| qs[self.me].is_empty())
            .map_err(|_| POISONED)?;
        Ok(queues[self.me].pop_front())
    }
}
