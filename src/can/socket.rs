//! Linux SocketCAN raw-socket [`FrameBus`] with nonblocking send and a `ppoll` receive timeout, so real CAN hardware is driven with no allocation and bounded waits on the hot path.

use std::cell::Cell;
use std::ffi::CString;
use std::io;
use std::marker::PhantomData;
use std::mem::size_of;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::time::{Duration, Instant};

use super::{poll_many, Arrival, Frame, FrameBus};
use crate::traits::IoError;

/// Kernel receive filter: a frame is delivered when `frame.id & mask == id & mask`.
#[derive(Debug, Clone, Copy)]
pub struct RxFilter {
    pub id: u32,
    pub mask: u32,
}

/// A socket on a real interface: it receives, and sends frames that the other local sockets on that interface also receive, so it is not a [`CommandBus`].
#[derive(Debug, Clone, Copy)]
pub struct Interface;

/// A clone of an [`Interface`] socket (see [`SocketBus::open_pair`]): the host's command handle, which the sensor socket never hears.
#[derive(Debug, Clone, Copy)]
pub struct Shared;

/// One end of a socketpair: point to point, so a send is never looped back to another local socket.
#[derive(Debug, Clone, Copy)]
pub struct Pair;

/// The command handle of [`SocketBus::open_pair`], the only way to send host commands on an interface without the sensor receiving them back (an AK command can decode as feedback).
pub type Commander = SocketBus<Shared>;

/// A SocketCAN [`FrameBus`] whose role `R` says what it may do: only a [`Commander`] or a socketpair end is a [`CommandBus`], so a motor cannot be built on a socket opened on its own:
///
/// ```compile_fail
/// use quantum_control_core::can::socket::SocketBus;
/// use quantum_control_core::can::{CanMotor, GenericV1};
///
/// let bus = SocketBus::open("vcan0", &[]).unwrap();
/// let _motor = CanMotor::<_, _, 1>::new(bus, GenericV1);
/// ```
pub struct SocketBus<R = Interface> {
    fd: OwnedFd,
    /// When this bus last had a frame taken by `recv_many` (a counter shared by the buses read together): the least recently served ready bus goes first.
    served: u64,
    /// Frames that arrived without a kernel timestamp and were stamped with the read time instead.
    unstamped: Cell<u64>,
    /// Where the bus is after a bus-off, shared by every handle on the socket: `BUS_OK`, `BUS_OFF` or `BUS_RESTARTED`.
    recovery: std::sync::Arc<std::sync::atomic::AtomicU8>,
    /// Bus-off events seen on this socket, shared by every handle on it.
    bus_offs: std::sync::Arc<std::sync::atomic::AtomicU64>,
    /// Typed operator resets seen on this socket, shared by every handle on it.
    operator_resets: std::sync::Arc<std::sync::atomic::AtomicU64>,
    role: PhantomData<R>,
}

/// No bus-off outstanding: commands may be sent.
pub const BUS_OK: u8 = 0;
/// The controller went bus-off and has not reported a restart.
pub const BUS_OFF: u8 = 1;
/// The controller restarted after a bus-off; commands stay refused until an operator calls reenable_after_bus_off.
pub const BUS_RESTARTED: u8 = 2;

fn check(rc: i32) -> io::Result<()> {
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

impl SocketBus<Pair> {
    /// Two connected buses over a Unix datagram socketpair carrying the same `can_frame` bytes as an interface, so the real
    /// `write`, `ppoll` and `read` path runs with no vcan or root. Unlike a CAN bus it is point to point: a frame sent on one end is received on the other.
    pub fn pair() -> io::Result<(Self, Self)> {
        let mut fds = [0; 2];
        // SAFETY: `fds` has room for the two descriptors the call fills in.
        check(unsafe {
            libc::socketpair(
                libc::AF_UNIX,
                libc::SOCK_DGRAM | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                0,
                fds.as_mut_ptr(),
            )
        })?;
        // SAFETY: both descriptors are fresh and nothing else owns them.
        let [a, b] = fds.map(|fd| unsafe { OwnedFd::from_raw_fd(fd) });
        stamp_arrivals(&a)?;
        stamp_arrivals(&b)?;
        Ok((Self::new(a), Self::new(b)))
    }
}

impl SocketBus<Interface> {
    /// Opens a nonblocking raw CAN socket on `ifname` (e.g. `can0`, `vcan0`) that receives only frames
    /// matching `filters`; an empty slice makes it transmit-only. Allocates, so call it before the loop starts.
    pub fn open(ifname: &str, filters: &[RxFilter]) -> io::Result<Self> {
        let name = CString::new(ifname).map_err(|_| io::ErrorKind::InvalidInput)?;
        // SAFETY: `name` is a valid C string.
        let ifindex = unsafe { libc::if_nametoindex(name.as_ptr()) };
        if ifindex == 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: plain syscall; the result is checked before use.
        let raw = unsafe {
            libc::socket(
                libc::PF_CAN,
                libc::SOCK_RAW | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                libc::CAN_RAW,
            )
        };
        check(raw)?;
        // SAFETY: `raw` is a fresh descriptor that nothing else owns.
        let fd = unsafe { OwnedFd::from_raw_fd(raw) };

        // SAFETY: all-zero is a valid `sockaddr_can`; the pointer and size describe it exactly.
        let mut addr: libc::sockaddr_can = unsafe { std::mem::zeroed() };
        addr.can_family = libc::AF_CAN as libc::sa_family_t;
        addr.can_ifindex = ifindex as i32;
        check(unsafe {
            libc::bind(
                raw,
                (&raw const addr).cast(),
                size_of::<libc::sockaddr_can>() as u32,
            )
        })?;

        let kernel_filters: Vec<libc::can_filter> = filters
            .iter()
            .map(|f| libc::can_filter {
                can_id: f.id,
                can_mask: f.mask,
            })
            .collect();
        // SAFETY: the pointer and byte length describe `kernel_filters`; zero length means "receive nothing".
        let len = size_of::<libc::can_filter>() * kernel_filters.len();
        check(unsafe {
            libc::setsockopt(
                raw,
                libc::SOL_CAN_RAW,
                libc::CAN_RAW_FILTER,
                kernel_filters.as_ptr().cast(),
                len as u32,
            )
        })?;
        stamp_arrivals(&fd)?;
        // Controller error frames (bus-off, restarted, error-passive) reach this socket, so a bus-off is seen as itself and not as silence.
        let errors: libc::can_err_mask_t =
            libc::CAN_ERR_BUSOFF | libc::CAN_ERR_RESTARTED | libc::CAN_ERR_CRTL;
        // SAFETY: the pointer and size describe the error mask.
        check(unsafe {
            libc::setsockopt(
                fd.as_raw_fd(),
                libc::SOL_CAN_RAW,
                libc::CAN_RAW_ERR_FILTER,
                (&raw const errors).cast(),
                size_of::<libc::can_err_mask_t>() as u32,
            )
        })?;
        Ok(Self::new(fd))
    }
}

/// Asks the kernel to attach the time each frame arrived (`CLOCK_REALTIME`) to it as a control message.
fn stamp_arrivals(fd: &OwnedFd) -> io::Result<()> {
    let on: libc::c_int = 1;
    // SAFETY: the pointer and size describe `on`.
    check(unsafe {
        libc::setsockopt(
            fd.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_TIMESTAMPNS,
            (&raw const on).cast(),
            size_of::<libc::c_int>() as u32,
        )
    })
}

/// Most sockets one `ppoll` waits on (its descriptor array lives on the stack).
/// CAN_EFF_FLAG in a SocketCAN can_id: the frame has a 29-bit identifier.
const EFF_FLAG: u32 = 0x8000_0000;
/// Identifier bits of an extended can_id.
const EFF_MASK: u32 = 0x1FFF_FFFF;

const MAX_POLLED: usize = 8;

impl<R> SocketBus<R> {
    fn new(fd: OwnedFd) -> Self {
        Self {
            fd,
            served: 0,
            unstamped: Cell::new(0),
            recovery: Default::default(),
            bus_offs: Default::default(),
            operator_resets: Default::default(),
            role: PhantomData,
        }
    }

    /// Records a bus-off; counts it only when the bus was not already off, so one event counts once.
    fn note_bus_off(&self) {
        use std::sync::atomic::Ordering::AcqRel;
        if self.recovery.swap(BUS_OFF, AcqRel) != BUS_OFF {
            self.bus_offs.fetch_add(1, AcqRel);
        }
    }

    /// Bus-off events on this socket since it was opened.
    pub fn bus_off_events(&self) -> u64 {
        self.bus_offs.load(std::sync::atomic::Ordering::Acquire)
    }

    /// Where the bus is after a bus-off: `BUS_OK`, `BUS_OFF` or `BUS_RESTARTED`.
    pub fn bus_recovery(&self) -> u8 {
        self.recovery.load(std::sync::atomic::Ordering::Acquire)
    }

    /// Applies one line the operator typed: only "reset" acts on the bus, as operator_reset does; any other line is ignored and returns None.
    pub fn operator_line(&self, line: &str) -> Option<bool> {
        if line.trim() != "reset" {
            return None;
        }
        self.operator_resets
            .fetch_add(1, std::sync::atomic::Ordering::AcqRel);
        self.operator_reset()
    }

    /// Typed resets on this socket since it was opened, counted whether or not a bus-off was outstanding.
    pub fn operator_reset_count(&self) -> u64 {
        self.operator_resets
            .load(std::sync::atomic::Ordering::Acquire)
    }

    /// What the operator's typed "reset" does to the bus: None if no bus-off is outstanding, otherwise whether the re-enable was granted (only after the controller's restart). Nothing but the operator calls this.
    pub fn operator_reset(&self) -> Option<bool> {
        (self.bus_recovery() != BUS_OK).then(|| self.reenable_after_bus_off())
    }

    /// Lets commands through again after a bus-off, only once the controller has reported its restart; returns false and changes nothing otherwise. The caller is the operator's explicit re-enable, never the loop itself.
    pub fn reenable_after_bus_off(&self) -> bool {
        self.recovery
            .compare_exchange(
                BUS_RESTARTED,
                BUS_OK,
                std::sync::atomic::Ordering::AcqRel,
                std::sync::atomic::Ordering::Acquire,
            )
            .is_ok()
    }

    /// How many frames so far carried no kernel arrival stamp (zero on a socket whose `SO_TIMESTAMPNS` works).
    pub fn unstamped_frames(&self) -> u64 {
        self.unstamped.get()
    }
}

impl SocketBus<Shared> {
    /// Another command handle on the same socket, for a second bus shard or a second sender.
    pub fn try_clone(&self) -> io::Result<Self> {
        let mut bus = Self::new(self.fd.try_clone()?);
        bus.recovery = self.recovery.clone();
        bus.bus_offs = self.bus_offs.clone();
        bus.operator_resets = self.operator_resets.clone();
        Ok(bus)
    }
}

impl SocketBus<Interface> {
    /// Opens one socket on `ifname` and returns its two handles: the sensor's, receiving `filters`, and the commander's, which transmits. Both are the same socket, so the sensor never receives what the commander sends (see [`Self::try_clone`]); this is the only way to get a command handle that is echo-safe for AK drives.
    pub fn open_pair(ifname: &str, filters: &[RxFilter]) -> io::Result<(Self, Commander)> {
        let sensor = Self::open(ifname, filters)?;
        let commander = sensor.try_clone()?;
        Ok((sensor, commander))
    }

    /// A second handle on the same socket, sharing its receive queue and its identity. SocketCAN does not loop a socket's own sends back to itself (CAN_RAW_RECV_OWN_MSGS is off by default), so a motor that transmits through a handle of the sensor's socket cannot have its commands delivered to the sensor, which separate sockets on one interface would allow.
    pub fn try_clone(&self) -> io::Result<Commander> {
        let mut bus = SocketBus::new(self.fd.try_clone()?);
        bus.recovery = self.recovery.clone();
        bus.bus_offs = self.bus_offs.clone();
        bus.operator_resets = self.operator_resets.clone();
        Ok(bus)
    }
}

impl<R> SocketBus<R> {
    /// Reads one waiting frame without blocking, with the instant the kernel received it (the read time if it did not say).
    fn read_frame(&self) -> Result<Option<(Frame, Instant)>, IoError> {
        // SAFETY: all-zero is a valid `can_frame` and `msghdr`.
        let (mut raw, mut msg): (libc::can_frame, libc::msghdr) = unsafe { std::mem::zeroed() };
        let size = size_of::<libc::can_frame>();
        let mut iov = libc::iovec {
            iov_base: (&raw mut raw).cast(),
            iov_len: size,
        };
        // Room, aligned for a `cmsghdr`, for the one timestamp control message.
        let mut control = [0u64; 8];
        msg.msg_iov = &raw mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control.as_mut_ptr().cast();
        msg.msg_controllen = size_of_val(&control) as _;
        // SAFETY: `msg` points at buffers that outlive the call and are as large as it says.
        let n = crate::phase::timed(crate::phase::Phase::Recv, || unsafe {
            libc::recvmsg(self.fd.as_raw_fd(), &raw mut msg, 0)
        });
        match usize::try_from(n) {
            // An error frame is never feedback: bus-off fails the read so the loop e-stops with the cause named; any other error is skipped.
            Ok(n) if n == size && raw.can_id & libc::CAN_ERR_FLAG != 0 => {
                if raw.can_id & libc::CAN_ERR_BUSOFF != 0 {
                    self.note_bus_off();
                    Err(IoError {
                        kind: "CAN bus off",
                    })
                } else {
                    // A restart is recorded but never clears the latch: commands wait for the operator.
                    if raw.can_id & libc::CAN_ERR_RESTARTED != 0 {
                        let _ = self.recovery.compare_exchange(
                            BUS_OFF,
                            BUS_RESTARTED,
                            std::sync::atomic::Ordering::AcqRel,
                            std::sync::atomic::Ordering::Acquire,
                        );
                    }
                    Ok(None)
                }
            }
            Ok(n) if n == size => Ok(Some((
                Frame {
                    id: raw.can_id & EFF_MASK,
                    len: raw.can_dlc.min(8),
                    data: raw.data,
                    extended: raw.can_id & EFF_FLAG != 0,
                },
                arrival_time(&msg).unwrap_or_else(|| {
                    self.unstamped.set(self.unstamped.get() + 1);
                    Instant::now()
                }),
            ))),
            _ if io::Error::last_os_error().kind() == io::ErrorKind::WouldBlock => Ok(None),
            _ => Err(IoError {
                kind: "CAN read failed",
            }),
        }
    }
}

/// The kernel's arrival timestamp in `msg` as a monotonic instant (now, less how long ago on the realtime clock it says the frame arrived), if it has one.
fn arrival_time(msg: &libc::msghdr) -> Option<Instant> {
    let now = Instant::now();
    // SAFETY: the control messages were just written by `recvmsg` and are walked with the libc macros.
    let stamp = unsafe {
        let mut cmsg = libc::CMSG_FIRSTHDR(msg);
        while !cmsg.is_null()
            && ((*cmsg).cmsg_level, (*cmsg).cmsg_type) != (libc::SOL_SOCKET, libc::SCM_TIMESTAMPNS)
        {
            cmsg = libc::CMSG_NXTHDR(msg, cmsg);
        }
        (!cmsg.is_null())
            .then(|| std::ptr::read_unaligned(libc::CMSG_DATA(cmsg).cast::<libc::timespec>()))
    };
    let sent = stamp?;
    let mut real = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `real` is valid for the call to write.
    unsafe { libc::clock_gettime(libc::CLOCK_REALTIME, &mut real) };
    let age_ns = (i128::from(real.tv_sec) - i128::from(sent.tv_sec)) * 1_000_000_000
        + i128::from(real.tv_nsec)
        - i128::from(sent.tv_nsec);
    Some(
        now.checked_sub(Duration::from_nanos(age_ns.max(0) as u64))
            .unwrap_or(now),
    )
}

impl<R> FrameBus for SocketBus<R> {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        // After a bus-off nothing is sent, e-stop frames included, until the operator re-enables: the drives' own watchdogs stop them meanwhile.
        if self.bus_recovery() != BUS_OK {
            return Err(IoError {
                kind: "CAN bus off: waiting for restart and operator re-enable",
            });
        }
        // SAFETY: all-zero is a valid `can_frame`.
        let mut raw: libc::can_frame = unsafe { std::mem::zeroed() };
        raw.can_id = if frame.extended {
            (frame.id & EFF_MASK) | EFF_FLAG
        } else {
            frame.id
        };
        raw.can_dlc = frame.len.min(8);
        raw.data = frame.data;
        let size = size_of::<libc::can_frame>();
        // SAFETY: the pointer and size describe `raw`.
        let n = crate::phase::timed(crate::phase::Phase::Send, || unsafe {
            libc::write(self.fd.as_raw_fd(), (&raw const raw).cast(), size)
        });
        match usize::try_from(n) {
            Ok(n) if n == size => Ok(()),
            _ if io::Error::last_os_error().kind() == io::ErrorKind::WouldBlock => Err(IoError {
                kind: "CAN tx queue full",
            }),
            // A controller in bus-off (restart-ms 0, as the bring-up sets it) refuses writes with ENETDOWN.
            _ if io::Error::last_os_error().raw_os_error() == Some(libc::ENETDOWN) => {
                self.note_bus_off();
                Err(IoError {
                    kind: "CAN bus off",
                })
            }
            _ => Err(IoError {
                kind: "CAN write failed",
            }),
        }
    }

    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        Ok(Self::recv_many_stamped(std::slice::from_mut(self), timeout)?.map(|a| (a.frame, a.at)))
    }

    /// One `ppoll` over every socket (up to [`MAX_POLLED`], more fall back to polling), so a loop on several interfaces wakes for whichever frame comes first and serves the ready buses in turn.
    fn recv_many_stamped(
        buses: &mut [Self],
        timeout: Duration,
    ) -> Result<Option<Arrival>, IoError> {
        if buses.len() > MAX_POLLED {
            return poll_many(buses, timeout);
        }
        let mut pfds = [libc::pollfd {
            fd: -1,
            events: libc::POLLIN,
            revents: 0,
        }; MAX_POLLED];
        for (pfd, bus) in pfds.iter_mut().zip(buses.iter()) {
            pfd.fd = bus.fd.as_raw_fd();
        }
        let ts = libc::timespec {
            tv_sec: timeout.as_secs() as libc::time_t,
            tv_nsec: timeout.subsec_nanos() as libc::c_long,
        };
        // SAFETY: `pfds` holds at least `buses.len()` valid entries and `ts` is valid for the call; no signal mask is changed.
        let waited = std::time::Instant::now();
        match crate::phase::timed(crate::phase::Phase::Wait, || unsafe {
            libc::ppoll(
                pfds.as_mut_ptr(),
                buses.len() as libc::nfds_t,
                &ts,
                std::ptr::null(),
            )
        }) {
            0 => {
                crate::phase::wait_timed_out(timeout, waited.elapsed());
                return Ok(None);
            }
            n if n < 0 && io::Error::last_os_error().kind() == io::ErrorKind::Interrupted => {
                return Ok(None)
            }
            n if n < 0 => {
                return Err(IoError {
                    kind: "CAN poll failed",
                })
            }
            _ => {}
        }
        // Round-robin among the ready buses, so a flooded bus cannot keep the others' frames waiting behind its backlog.
        while let Some(i) = (0..buses.len())
            .filter(|&i| pfds[i].revents != 0)
            .min_by_key(|&i| buses[i].served)
        {
            pfds[i].revents = 0;
            if let Some((frame, at)) = buses[i].read_frame()? {
                buses[i].served = buses.iter().map(|b| b.served).max().unwrap_or(0) + 1;
                return Ok(Some(Arrival { frame, at, bus: i }));
            }
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Sends one raw frame, with whatever id bits the test needs, to the other end of a socketpair.
    pub(super) fn send_raw(to: &SocketBus<Pair>, can_id: u32) {
        let mut raw: libc::can_frame = unsafe { std::mem::zeroed() };
        raw.can_id = can_id;
        raw.can_dlc = 8;
        let n = unsafe {
            libc::write(
                to.fd.as_raw_fd(),
                (&raw const raw).cast(),
                size_of::<libc::can_frame>(),
            )
        };
        assert_eq!(n as usize, size_of::<libc::can_frame>());
    }

    /// A bus-off error frame fails the read as "CAN bus off", other error frames are skipped rather than decoded as feedback, and the data frame behind them still arrives.
    #[test]
    fn error_frames_are_never_feedback_and_a_bus_off_is_named() {
        let (mut a, b) = SocketBus::pair().unwrap();
        send_raw(&b, libc::CAN_ERR_FLAG | libc::CAN_ERR_CRTL | 0x123);
        assert_eq!(a.recv(Duration::from_millis(50)).unwrap(), None);
        send_raw(&b, libc::CAN_ERR_FLAG | libc::CAN_ERR_BUSOFF);
        assert_eq!(
            a.recv(Duration::from_millis(50)).unwrap_err().kind,
            "CAN bus off"
        );
        send_raw(&b, 0x123);
        assert_eq!(
            a.recv(Duration::from_millis(50)).unwrap().unwrap().id,
            0x123
        );
    }

    /// A second handle on the same socketpair end, sharing its bus-off state, as the commander shares the sensor's on an interface.
    fn handle(bus: &SocketBus<Pair>) -> SocketBus<Pair> {
        let mut h = SocketBus::new(bus.fd.try_clone().unwrap());
        h.recovery = bus.recovery.clone();
        h.bus_offs = bus.bus_offs.clone();
        h.operator_resets = bus.operator_resets.clone();
        h
    }

    fn frame() -> Frame {
        Frame {
            id: 0x123,
            len: 0,
            data: [0; 8],
            extended: false,
        }
    }

    /// After a bus-off, commands stay refused through the controller's restart, on every handle of the socket, until the operator re-enables; a re-enable before the restart is refused.
    #[test]
    fn commands_wait_for_the_restart_and_then_for_the_operator() {
        let (mut sensor, peer) = SocketBus::pair().unwrap();
        let mut commander = handle(&sensor);
        assert!(commander.send(&frame()).is_ok());
        send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_BUSOFF);
        assert!(sensor.recv(Duration::from_millis(50)).is_err());
        assert_eq!(commander.bus_recovery(), BUS_OFF);
        assert!(commander.send(&frame()).is_err());
        assert!(!commander.reenable_after_bus_off(), "no restart yet");
        send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_RESTARTED);
        assert_eq!(sensor.recv(Duration::from_millis(50)).unwrap(), None);
        assert_eq!(sensor.bus_recovery(), BUS_RESTARTED);
        assert!(
            commander.send(&frame()).is_err(),
            "a restart alone never resumes commands"
        );
        assert!(commander.reenable_after_bus_off());
        assert_eq!(sensor.bus_recovery(), BUS_OK);
        assert!(commander.send(&frame()).is_ok());
    }
}

#[cfg(test)]
mod operator_tests {
    use super::*;

    /// The operator's reset does nothing while the bus is fine, is refused while the bus-off has not been followed by a restart, and re-enables only after the restart; reading frames never re-enables.
    #[test]
    fn the_operator_reset_re_enables_only_after_the_restart_and_nothing_does_it_automatically() {
        let (mut sensor, peer) = SocketBus::pair().unwrap();
        assert_eq!(sensor.operator_reset(), None);
        tests::send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_BUSOFF);
        assert!(sensor.recv(Duration::from_millis(50)).is_err());
        assert_eq!(sensor.operator_reset(), Some(false));
        tests::send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_RESTARTED);
        for _ in 0..3 {
            let _ = sensor.recv(Duration::from_millis(10));
        }
        assert_eq!(
            sensor.bus_recovery(),
            BUS_RESTARTED,
            "no automatic re-enable"
        );
        assert_eq!(sensor.operator_reset(), Some(true));
        assert_eq!(sensor.bus_recovery(), BUS_OK);
        assert_eq!(sensor.operator_reset(), None);
    }
}

#[cfg(test)]
mod operator_line_tests {
    use super::*;

    /// Only the typed line "reset" reaches the bus: other lines leave a restarted bus latched, and "reset" re-enables it once.
    #[test]
    fn only_the_typed_reset_line_re_enables_the_bus() {
        let (mut sensor, peer) = SocketBus::pair().unwrap();
        tests::send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_BUSOFF);
        assert!(sensor.recv(Duration::from_millis(50)).is_err());
        tests::send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_RESTARTED);
        assert_eq!(sensor.recv(Duration::from_millis(50)).unwrap(), None);
        assert_eq!(sensor.operator_line("status"), None);
        assert_eq!(sensor.operator_line(""), None);
        assert_eq!(sensor.bus_recovery(), BUS_RESTARTED);
        assert_eq!(sensor.operator_line("  reset "), Some(true));
        assert_eq!(sensor.bus_recovery(), BUS_OK);
    }
}

/// Reads the operator's lines from input until it ends: a line "reset" asks for the operator reset through on_reset, a line "stop" asks the loop to stop and e-stop the drives through on_stop, and re-enables the bus after a bus-off once the controller reported its restart, reporting each outcome; nothing else re-enables the bus. The demo runs this on its stdin thread.
pub fn serve_operator<Role, R: std::io::BufRead>(
    bus: &SocketBus<Role>,
    input: R,
    mut on_reset: impl FnMut(),
    mut on_stop: impl FnMut(),
    mut report: impl FnMut(&str),
) {
    for line in input.lines().map_while(Result::ok) {
        if line.trim() == "reset" {
            on_reset();
        }
        if line.trim() == "stop" {
            on_stop();
        }
        match bus.operator_line(&line) {
            Some(true) => report("bus re-enable after bus-off: granted"),
            Some(false) => report(
                "bus re-enable after bus-off: refused: the controller has not reported its restart",
            ),
            None => {}
        }
    }
}

#[cfg(test)]
mod operator_thread_tests {
    use super::*;
    use std::io::Write;

    /// End to end on the operator thread: a bus-off stops commands, the restart alone does not resume them, typing "reset" on the thread's input does, and commands flow again; a "reset" typed before the restart is refused.
    #[test]
    fn the_operator_thread_re_enables_the_bus_only_after_bus_off_restart_and_a_typed_reset() {
        let (mut sensor, peer) = SocketBus::pair().unwrap();
        let mut commander: SocketBus<Pair> = SocketBus::new(sensor.fd.try_clone().unwrap());
        commander.recovery = sensor.recovery.clone();
        commander.bus_offs = sensor.bus_offs.clone();
        commander.operator_resets = sensor.operator_resets.clone();
        let frame = Frame {
            id: 0x123,
            len: 0,
            data: [0; 8],
            extended: false,
        };
        let (mut typed, input) = std::os::unix::net::UnixStream::pair().unwrap();
        let bus: SocketBus<Pair> = SocketBus::new(sensor.fd.try_clone().unwrap());
        let recovery = sensor.recovery.clone();
        let mut bus = bus;
        bus.recovery = recovery;
        bus.bus_offs = sensor.bus_offs.clone();
        bus.operator_resets = sensor.operator_resets.clone();
        let (reports, reported) = std::sync::mpsc::channel();
        let resets = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let counted = resets.clone();
        let thread = std::thread::spawn(move || {
            serve_operator(
                &bus,
                std::io::BufReader::new(input),
                || {
                    counted.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                },
                || {},
                |line| reports.send(line.to_string()).unwrap(),
            )
        });
        let wait = |rx: &std::sync::mpsc::Receiver<String>| {
            rx.recv_timeout(Duration::from_secs(2)).unwrap()
        };

        assert!(commander.send(&frame).is_ok());
        tests::send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_BUSOFF);
        assert_eq!(
            sensor.recv(Duration::from_millis(50)).unwrap_err().kind,
            "CAN bus off"
        );
        assert!(commander.send(&frame).is_err(), "bus-off stops commands");

        writeln!(typed, "reset").unwrap();
        assert!(wait(&reported).contains("refused"), "no restart yet");
        assert!(commander.send(&frame).is_err());

        tests::send_raw(&peer, libc::CAN_ERR_FLAG | libc::CAN_ERR_RESTARTED);
        assert_eq!(sensor.recv(Duration::from_millis(50)).unwrap(), None);
        assert!(
            commander.send(&frame).is_err(),
            "a restart alone never resumes commands"
        );

        writeln!(typed, "status").unwrap();
        writeln!(typed, "reset").unwrap();
        assert!(wait(&reported).contains("granted"));
        assert!(commander.send(&frame).is_ok(), "commands flow again");
        assert_eq!(sensor.bus_recovery(), BUS_OK);
        drop(typed);
        thread.join().unwrap();
        assert_eq!(resets.load(std::sync::atomic::Ordering::Relaxed), 2);
        assert_eq!(
            sensor.operator_reset_count(),
            2,
            "both typed resets are counted"
        );
        assert_eq!(
            sensor.bus_off_events(),
            1,
            "one bus-off counts once, however many reads and sends it fails"
        );
    }

    /// A typed "stop" calls the stop handler once; other lines do not.
    #[test]
    fn a_typed_stop_calls_the_stop_handler() {
        let (sensor, _peer) = SocketBus::pair().unwrap();
        let bus: SocketBus<Pair> = SocketBus::new(sensor.fd.try_clone().unwrap());
        let mut stops = 0;
        let input = std::io::Cursor::new(b"status\nstop\nreset\n  stop  \n".to_vec());
        serve_operator(&bus, input, || {}, || stops += 1, |_| {});
        assert_eq!(stops, 2);
    }
}
