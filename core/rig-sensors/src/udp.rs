use anyhow::{Context, Result};
use nix::cmsg_space;
use nix::sys::socket::{recvmsg, setsockopt, sockopt, ControlMessageOwned, MsgFlags};
use nix::sys::time::TimeSpec;
use socket2::{Domain, Protocol, Socket, Type};
use std::io::{self, IoSliceMut};
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::os::fd::AsRawFd;
use std::time::{SystemTime, UNIX_EPOCH};

/// Bind 0.0.0.0:`port` with SO_TIMESTAMPNS and a `rcvbuf`-byte receive buffer. No SO_REUSE*:
/// a second recorder on the same port must fail loudly, not silently split the stream.
/// Returns the real buffer size (Linux doubles the request and caps it at `rmem_max`).
pub fn bind_udp(port: u16, rcvbuf: usize) -> Result<(UdpSocket, usize)> {
    let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    s.set_recv_buffer_size(rcvbuf)?;
    setsockopt(&s, sockopt::ReceiveTimestampns, &true).context("SO_TIMESTAMPNS")?;
    s.bind(&SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, port).into()).with_context(|| format!("bind udp {port}"))?;
    let actual = s.recv_buffer_size()?;
    Ok((s.into(), actual))
}

/// Receive one datagram, returning its length and kernel receive time (ns since the Unix epoch;
/// falls back to `SystemTime::now()` if no timestamp cmsg arrived). Honours the socket's read timeout
/// (`WouldBlock`/`TimedOut`). A datagram larger than `buf` is an `InvalidData` error, never a silent truncation.
pub fn recv_stamped(sock: &UdpSocket, buf: &mut [u8]) -> io::Result<(usize, u64)> {
    let mut cmsg = cmsg_space!(TimeSpec);
    let mut iov = [IoSliceMut::new(buf)];
    let msg = recvmsg::<()>(sock.as_raw_fd(), &mut iov, Some(&mut cmsg), MsgFlags::empty())
        .map_err(|e| io::Error::from_raw_os_error(e as i32))?;
    if msg.flags.contains(MsgFlags::MSG_TRUNC) {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "datagram truncated"));
    }
    let ts = msg
        .cmsgs()
        .map_err(|e| io::Error::from_raw_os_error(e as i32))?
        .find_map(|c| match c {
            ControlMessageOwned::ScmTimestampns(t) => Some(t.tv_sec() as u64 * 1_000_000_000 + t.tv_nsec() as u64),
            _ => None,
        })
        .unwrap_or_else(|| SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64));
    Ok((msg.bytes, ts))
}
