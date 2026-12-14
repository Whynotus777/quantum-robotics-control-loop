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
    role: PhantomData<R>,
}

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
            role: PhantomData,
        }
    }

    /// How many frames so far carried no kernel arrival stamp (zero on a socket whose `SO_TIMESTAMPNS` works).
    pub fn unstamped_frames(&self) -> u64 {
        self.unstamped.get()
    }
}

impl SocketBus<Shared> {
    /// Another command handle on the same socket, for a second bus shard or a second sender.
    pub fn try_clone(&self) -> io::Result<Self> {
        Ok(Self::new(self.fd.try_clone()?))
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
        Ok(SocketBus::new(self.fd.try_clone()?))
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
        let n = unsafe { libc::recvmsg(self.fd.as_raw_fd(), &raw mut msg, 0) };
        match usize::try_from(n) {
            // An error frame is never feedback: bus-off fails the read so the loop e-stops with the cause named; any other error is skipped.
            Ok(n) if n == size && raw.can_id & libc::CAN_ERR_FLAG != 0 => {
                if raw.can_id & libc::CAN_ERR_BUSOFF != 0 {
                    Err(IoError {
                        kind: "CAN bus off",
                    })
                } else {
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
        let n = unsafe { libc::write(self.fd.as_raw_fd(), (&raw const raw).cast(), size) };
        match usize::try_from(n) {
            Ok(n) if n == size => Ok(()),
            _ if io::Error::last_os_error().kind() == io::ErrorKind::WouldBlock => Err(IoError {
                kind: "CAN tx queue full",
            }),
            // A controller in bus-off (restart-ms 0, as the bring-up sets it) refuses writes with ENETDOWN.
            _ if io::Error::last_os_error().raw_os_error() == Some(libc::ENETDOWN) => {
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
        match unsafe {
            libc::ppoll(
                pfds.as_mut_ptr(),
                buses.len() as libc::nfds_t,
                &ts,
                std::ptr::null(),
            )
        } {
            0 => return Ok(None),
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
    fn send_raw(to: &SocketBus<Pair>, can_id: u32) {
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
}
