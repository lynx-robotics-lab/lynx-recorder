//! `--tap`: a lossy live copy of every recorded packet, sent as Unix datagrams to a socket the UI binds.
//! One datagram carries one or more records back to back (the `.rpk` layout), batched to cut syscalls
//! and to let the reader's kernel queue hold far more traffic than one record per datagram would.
use crossbeam_channel::{bounded, RecvTimeoutError, Sender};
use rig_sensors::RawPacket;
use socket2::{Domain, Socket, Type};
use std::io;
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::time::{Duration, Instant};

const TAP_CAP: usize = 8192;
/// A batch is sent at this many bytes, this many records, or `BATCH_WAIT` after its first record.
const BATCH_BYTES: usize = 48 * 1024;
const BATCH_RECORDS: usize = 16;
const BATCH_WAIT: Duration = Duration::from_millis(2);
/// Requested `SO_SNDBUF`; the kernel caps it at `net.core.wmem_max` (and doubles what it grants).
pub const SNDBUF: usize = 4 << 20;

/// The writer's side of the tap. Never blocks: a full queue or any send error drops the packet and
/// counts it in `dropped`.
pub struct Tap {
    tx: Sender<RawPacket>,
    dropped: Arc<AtomicU64>,
    /// The `SO_SNDBUF` the kernel actually granted, in bytes.
    pub sndbuf: usize,
}

/// `[u64 host_rx_ns][u64 sensor_ts_ns][u8 sync][u8 kind][u16 len][payload]`: the `.rpk` record layout.
/// Appends one record to `out`.
pub fn record(p: &RawPacket, out: &mut Vec<u8>) {
    out.extend_from_slice(&p.host_rx_ns.to_le_bytes());
    out.extend_from_slice(&p.sensor_ts_ns.to_le_bytes());
    out.extend_from_slice(&[p.sync, p.kind]);
    out.extend_from_slice(&(p.payload.len() as u16).to_le_bytes());
    out.extend_from_slice(&p.payload);
}

impl Tap {
    /// Starts the detached sender thread; it ends when the `Tap` is dropped. rigd only sends to `path`:
    /// it never binds or unlinks it, and a missing listener (ENOENT, ECONNREFUSED) or a full one (EAGAIN)
    /// just counts as dropped (every record of the batch that could not be sent).
    pub fn spawn(path: PathBuf, dropped: Arc<AtomicU64>) -> io::Result<Self> {
        let s = Socket::new(Domain::UNIX, Type::DGRAM, None)?;
        let _ = s.set_send_buffer_size(SNDBUF); // best effort
        let sndbuf = s.send_buffer_size().unwrap_or(0);
        let sock = UnixDatagram::from(OwnedFd::from(s));
        sock.set_nonblocking(true)?;
        let (tx, rx) = bounded::<RawPacket>(TAP_CAP);
        let d = dropped.clone();
        std::thread::spawn(move || {
            let mut buf = Vec::with_capacity(BATCH_BYTES + 2048);
            let (mut n, mut deadline) = (0u64, Instant::now());
            loop {
                let got = if n == 0 { rx.recv().map_err(|_| RecvTimeoutError::Disconnected) } else { rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) };
                let gone = match got {
                    Ok(p) => {
                        if n == 0 {
                            deadline = Instant::now() + BATCH_WAIT;
                        }
                        record(&p, &mut buf);
                        n += 1;
                        false
                    }
                    Err(RecvTimeoutError::Timeout) => false,
                    Err(RecvTimeoutError::Disconnected) => true,
                };
                if n > 0 && (gone || buf.len() >= BATCH_BYTES || n >= BATCH_RECORDS as u64 || Instant::now() >= deadline) {
                    if sock.send_to(&buf, &path).is_err() {
                        d.fetch_add(n, Relaxed);
                    }
                    buf.clear();
                    n = 0;
                }
                if gone {
                    break;
                }
            }
        });
        Ok(Self { tx, dropped, sndbuf })
    }

    pub fn send(&self, p: RawPacket) {
        if self.tx.try_send(p).is_err() {
            self.dropped.fetch_add(1, Relaxed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn record_is_rpk_header_then_payload() {
        let p = RawPacket { host_rx_ns: 1, sensor_ts_ns: 2, sync: 2, kind: 1, payload: vec![9, 8, 7] };
        let mut b = vec![5];
        record(&p, &mut b);
        assert_eq!(b, [&[5][..], &1u64.to_le_bytes(), &2u64.to_le_bytes(), &[2, 1, 3, 0, 9, 8, 7]].concat());
    }

    #[test]
    fn no_listener_counts_dropped() {
        let dropped = Arc::new(AtomicU64::new(0));
        let tap = Tap::spawn(PathBuf::from("/nonexistent/tap.sock"), dropped.clone()).unwrap();
        for _ in 0..10 {
            tap.send(RawPacket { host_rx_ns: 1, sensor_ts_ns: 0, sync: 0, kind: 0, payload: vec![1] });
        }
        let t = std::time::Instant::now();
        while dropped.load(Relaxed) < 10 {
            assert!(t.elapsed() < std::time::Duration::from_secs(5), "{}", dropped.load(Relaxed));
            std::thread::yield_now();
        }
    }
}
