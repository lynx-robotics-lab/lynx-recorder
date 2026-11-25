//! `--tap`: a lossy live copy of every recorded packet, sent as Unix datagrams to a socket the UI binds.
use crossbeam_channel::{bounded, Sender};
use rig_sensors::RawPacket;
use std::io;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;

const TAP_CAP: usize = 8192;

/// The writer's side of the tap. Never blocks: a full queue or any send error drops the packet and
/// counts it in `dropped`.
pub struct Tap {
    tx: Sender<RawPacket>,
    dropped: Arc<AtomicU64>,
}

/// `[u64 host_rx_ns][u64 sensor_ts_ns][u8 sync][u8 kind][u16 len][payload]`: the `.rpk` record layout.
pub fn datagram(p: &RawPacket, out: &mut Vec<u8>) {
    out.clear();
    out.extend_from_slice(&p.host_rx_ns.to_le_bytes());
    out.extend_from_slice(&p.sensor_ts_ns.to_le_bytes());
    out.extend_from_slice(&[p.sync, p.kind]);
    out.extend_from_slice(&(p.payload.len() as u16).to_le_bytes());
    out.extend_from_slice(&p.payload);
}

impl Tap {
    /// Starts the detached sender thread; it ends when the `Tap` is dropped. rigd only sends to `path`:
    /// it never binds or unlinks it, and a missing listener (ENOENT, ECONNREFUSED) or a full one (EAGAIN)
    /// just counts as dropped.
    pub fn spawn(path: PathBuf, dropped: Arc<AtomicU64>) -> io::Result<Self> {
        let sock = UnixDatagram::unbound()?;
        sock.set_nonblocking(true)?;
        let (tx, rx) = bounded::<RawPacket>(TAP_CAP);
        let d = dropped.clone();
        std::thread::spawn(move || {
            let mut buf = Vec::with_capacity(2048);
            for p in rx {
                datagram(&p, &mut buf);
                if sock.send_to(&buf, &path).is_err() {
                    d.fetch_add(1, Relaxed);
                }
            }
        });
        Ok(Self { tx, dropped })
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
    fn datagram_is_rpk_header_then_payload() {
        let p = RawPacket { host_rx_ns: 1, sensor_ts_ns: 2, sync: 2, kind: 1, payload: vec![9, 8, 7] };
        let mut b = vec![5; 99];
        datagram(&p, &mut b);
        assert_eq!(b, [&1u64.to_le_bytes()[..], &2u64.to_le_bytes(), &[2, 1, 3, 0, 9, 8, 7]].concat());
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
