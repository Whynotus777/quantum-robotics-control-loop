//! Linux SocketCAN raw-socket [`FrameBus`] with nonblocking send and a `ppoll` receive timeout, so real CAN hardware is driven with no allocation and bounded waits on the hot path.

use std::ffi::CString;
use std::io;
use std::mem::size_of;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::time::Duration;

use super::{poll_many, Frame, FrameBus};
use crate::traits::IoError;

/// Kernel receive filter: a frame is delivered when `frame.id & mask == id & mask`.
#[derive(Debug, Clone, Copy)]
pub struct RxFilter {
    pub id: u32,
    pub mask: u32,
}

pub struct SocketBus {
    fd: OwnedFd,
    /// When this bus last had a frame taken by `recv_many` (a counter shared by the buses read together): the least recently served ready bus goes first.
    served: u64,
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
        Ok((Self { fd: a, served: 0 }, Self { fd: b, served: 0 }))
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
        Ok(Self { fd, served: 0 })
    }
}

/// Most sockets one `ppoll` waits on (its descriptor array lives on the stack).
const MAX_POLLED: usize = 8;

impl SocketBus {
    /// Reads one waiting frame without blocking.
    fn read_frame(&self) -> Result<Option<Frame>, IoError> {
        // SAFETY: all-zero is a valid `can_frame`.
        let mut raw: libc::can_frame = unsafe { std::mem::zeroed() };
        let size = size_of::<libc::can_frame>();
        // SAFETY: the pointer and size describe `raw`.
        let n = unsafe { libc::read(self.fd.as_raw_fd(), (&raw mut raw).cast(), size) };
        match usize::try_from(n) {
            Ok(n) if n == size => Ok(Some(Frame {
                id: raw.can_id,
                len: raw.can_dlc.min(8),
                data: raw.data,
            })),
            _ if io::Error::last_os_error().kind() == io::ErrorKind::WouldBlock => Ok(None),
            _ => Err(IoError {
                kind: "CAN read failed",
            }),
        }
    }
}

impl FrameBus for SocketBus {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        // SAFETY: all-zero is a valid `can_frame`.
        let mut raw: libc::can_frame = unsafe { std::mem::zeroed() };
        raw.can_id = frame.id;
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

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, IoError> {
        Self::recv_many(std::slice::from_mut(self), timeout)
    }

    /// One `ppoll` over every socket (up to [`MAX_POLLED`], more fall back to polling), so a loop on several interfaces wakes for whichever frame comes first and serves the ready buses in turn.
    fn recv_many(buses: &mut [Self], timeout: Duration) -> Result<Option<Frame>, IoError> {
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
            if let Some(frame) = buses[i].read_frame()? {
                buses[i].served = buses.iter().map(|b| b.served).max().unwrap_or(0) + 1;
                return Ok(Some(frame));
            }
        }
        Ok(None)
    }
}
