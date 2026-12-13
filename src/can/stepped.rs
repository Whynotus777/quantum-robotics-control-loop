//! A single-threaded virtual-time bus with a simulated drive that steps whenever the host waits, so end-to-end loop tests give the same result under any host load.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::{Duration, Instant};

use super::sim_drive::SimDrive;
use super::{Arrival, DriveSide, Frame, FrameBus};
use crate::clock::Clock;
use crate::traits::IoError;

/// How often the simulated drive ticks.
const TICK: Duration = Duration::from_millis(1);

struct World<const N: usize> {
    now: Instant,
    next_tick: Instant,
    /// Host frames the drive has not read yet.
    to_drive: VecDeque<(Frame, Instant)>,
    /// Drive frames the sensor has not read yet.
    to_sensor: VecDeque<(Frame, Instant)>,
    drive: SimDrive<N>,
}

/// The shared world; clone it to make endpoints and the clock.
pub struct StepWorld<const N: usize>(Rc<RefCell<World<N>>>);

impl<const N: usize> Clone for StepWorld<N> {
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}

impl<const N: usize> StepWorld<N> {
    pub fn new(side: Box<dyn DriveSide + Send>) -> Self {
        let now = Instant::now();
        let mut drive = SimDrive::new(side);
        drive.on_bus_clock(now);
        Self(Rc::new(RefCell::new(World {
            now,
            next_tick: now + TICK,
            to_drive: VecDeque::new(),
            to_sensor: VecDeque::new(),
            drive,
        })))
    }

    /// [`Self::new`] with a drive the caller prepared (a hard stop, say).
    pub fn with_drive(mut drive: SimDrive<N>) -> Self {
        let world = Self::new(Box::new(super::GenericV1));
        drive.on_bus_clock(world.now());
        world.0.borrow_mut().drive = drive;
        world
    }

    /// A host endpoint: the sensor listens, the motor only sends.
    pub fn endpoint(&self, listen: bool) -> StepBus<N> {
        StepBus {
            world: self.clone(),
            listen,
        }
    }

    fn advance_to(&self, target: Instant) {
        let mut w = self.0.borrow_mut();
        while w.next_tick <= target {
            w.now = w.next_tick;
            w.next_tick += TICK;
            let World {
                drive,
                to_drive,
                to_sensor,
                now,
                ..
            } = &mut *w;
            let mut port = DrivePort {
                to_drive,
                to_sensor,
                now: *now,
            };
            drive.tick(&mut port).expect("drive tick");
        }
        w.now = w.now.max(target);
    }
}

impl<const N: usize> Clock for StepWorld<N> {
    fn now(&self) -> Instant {
        self.0.borrow().now
    }

    fn sleep_until(&self, deadline: Instant, _spin_tail: Duration) {
        self.advance_to(deadline);
    }
}

/// The drive's side of the bus: it only polls, so its reads never move time.
struct DrivePort<'a> {
    to_drive: &'a mut VecDeque<(Frame, Instant)>,
    to_sensor: &'a mut VecDeque<(Frame, Instant)>,
    now: Instant,
}

impl FrameBus for DrivePort<'_> {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        self.to_sensor.push_back((*frame, self.now));
        Ok(())
    }

    fn recv_stamped(&mut self, _timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        Ok(self.to_drive.pop_front())
    }

    fn now(&self) -> Instant {
        self.now
    }
}

pub struct StepBus<const N: usize> {
    world: StepWorld<N>,
    listen: bool,
}

impl<const N: usize> FrameBus for StepBus<N> {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        let mut w = self.world.0.borrow_mut();
        let now = w.now;
        w.to_drive.push_back((*frame, now));
        Ok(())
    }

    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        Ok(Self::recv_many_stamped(std::slice::from_mut(self), timeout)?.map(|a| (a.frame, a.at)))
    }

    /// Waits in virtual time: the drive steps until a frame is waiting or the timeout has passed.
    fn recv_many_stamped(
        buses: &mut [Self],
        timeout: Duration,
    ) -> Result<Option<Arrival>, IoError> {
        let Some(first) = buses.first() else {
            return Ok(None);
        };
        let world = first.world.clone();
        let deadline = world.now() + timeout;
        loop {
            {
                let mut w = world.0.borrow_mut();
                for (bus, b) in buses.iter().enumerate() {
                    if b.listen {
                        if let Some((frame, at)) = w.to_sensor.pop_front() {
                            return Ok(Some(Arrival { frame, at, bus }));
                        }
                    }
                }
            }
            let next = world.0.borrow().next_tick;
            if timeout.is_zero() || next > deadline {
                world.advance_to(deadline);
                let mut w = world.0.borrow_mut();
                for (bus, b) in buses.iter().enumerate() {
                    if b.listen {
                        if let Some((frame, at)) = w.to_sensor.pop_front() {
                            return Ok(Some(Arrival { frame, at, bus }));
                        }
                    }
                }
                return Ok(None);
            }
            world.advance_to(next);
        }
    }

    fn now(&self) -> Instant {
        self.world.now()
    }
}

impl<const N: usize> super::CommandBus for StepBus<N> {}
