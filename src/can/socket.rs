//! Linux SocketCAN raw-socket [`FrameBus`] with nonblocking send and a `ppoll` receive timeout, so real CAN hardware is driven with no allocation and bounded waits on the hot path.

use std::cell::Cell;
use std::collections::VecDeque;
use std::ffi::CString;
use std::io;
use std::mem::size_of;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use super::{poll_many, Arrival, Frame, FrameBus};
use crate::traits::IoError;

/// Frames this process sent and no sensor socket has matched yet, oldest first.
static SENT: Mutex<VecDeque<(u32, Frame)>> = Mutex::new(VecDeque::new());
const SENT_CAPACITY: usize = 256;

/// Removes one recorded send of `frame` on interface `ifindex`, if there is one: the frame is then an echo of it.
fn take_sent(ifindex: u32, frame: &Frame) -> bool {
    let mut sent = SENT.lock().unwrap_or_else(|e| e.into_inner());
    match sent.iter().position(|&(i, f)| i == ifindex && f == *frame) {
        Some(at) => {
            sent.remove(at);
            true
        }
        None => false,
    }
}

/// MSG_DONTROUTE in the flags of a received CAN frame: it was sent by a local socket, not received from the bus.
const LOCAL_FRAME: i32 = libc::MSG_DONTROUTE;

/// Kernel receive filter: a frame is delivered when `frame.id & mask == id & mask`.
#[derive(Debug, Clone, Copy)]
pub struct RxFilter {
    pub id: u32,
    pub mask: u32,
}

pub struct SocketBus {
    fd: OwnedFd,
    /// Interface index, to tell frames of different interfaces apart in the record of sent frames.
    ifindex: u32,
    /// Opened transmit-only (no filters), as the host's command socket is: its sends are recorded so sensor sockets can recognise their echoes.
    records_sends: bool,
    /// Set on a sensor socket: drop frames that this process sent on the same interface (see [`SocketBus::ignore_own_frames`]).
    ignore_own: bool,
    /// When this bus last had a frame taken by `recv_many` (a counter shared by the buses read together): the least recently served ready bus goes first.
    served: u64,
    /// Frames that arrived without a kernel timestamp and were stamped with the read time instead.
    unstamped: Cell<u64>,
}

fn check(rc: i32) -> io::Result<()> {
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

impl SocketBus {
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
        Ok((Self::new(a, 0), Self::new(b, 0)))
    }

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
        let mut bus = Self::new(fd, ifindex);
        bus.records_sends = filters.is_empty();
        Ok(bus)
    }

    /// Stops this socket from delivering frames that sockets of this process sent on the same interface. SocketCAN loops every sent frame back to the other local sockets, so a sensor socket would otherwise hear the host's own commands, which for the AK drives share the id and can share the bytes of a reply. Frames sent by other processes on this host still arrive, as does everything a drive sends over a real bus.
    pub fn ignore_own_frames(mut self) -> Self {
        self.ignore_own = true;
        self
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

impl SocketBus {
    fn new(fd: OwnedFd, ifindex: u32) -> Self {
        Self {
            fd,
            ifindex,
            ignore_own: false,
            records_sends: false,
            served: 0,
            unstamped: Cell::new(0),
        }
    }

    /// How many frames so far carried no kernel arrival stamp (zero on a socket whose `SO_TIMESTAMPNS` works).
    pub fn unstamped_frames(&self) -> u64 {
        self.unstamped.get()
    }

    /// The next frame that is not an echo of one this process sent, or None if none is waiting.
    fn read_kept(&self) -> Result<Option<(Frame, Instant)>, IoError> {
        loop {
            let Some((frame, at, local)) = self.read_frame()? else {
                return Ok(None);
            };
            if !(self.ignore_own && local && take_sent(self.ifindex, &frame)) {
                return Ok(Some((frame, at)));
            }
        }
    }

    /// Reads one waiting frame without blocking, with the instant the kernel received it (the read time if it did not say).
    fn read_frame(&self) -> Result<Option<(Frame, Instant, bool)>, IoError> {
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
                msg.msg_flags & LOCAL_FRAME != 0,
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

impl FrameBus for SocketBus {
    fn ignore_own_frames(&mut self) {
        self.ignore_own = self.ifindex != 0;
    }

    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        if self.ifindex != 0 && self.records_sends {
            let mut sent = SENT.lock().unwrap_or_else(|e| e.into_inner());
            if sent.len() == SENT_CAPACITY {
                sent.pop_front();
            }
            sent.push_back((self.ifindex, *frame));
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
        let n = unsafe { libc::write(self.fd.as_raw_fd(), (&raw const raw).cast(), size) };
        match usize::try_from(n) {
            Ok(n) if n == size => Ok(()),
            _ if io::Error::last_os_error().kind() == io::ErrorKind::WouldBlock => Err(IoError {
                kind: "CAN tx queue full",
            }),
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
            if let Some((frame, at)) = buses[i].read_kept()? {
                buses[i].served = buses.iter().map(|b| b.served).max().unwrap_or(0) + 1;
                return Ok(Some(Arrival { frame, at, bus: i }));
            }
        }
        Ok(None)
    }
}
