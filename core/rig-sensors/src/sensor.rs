use rig_rec::SensorMeta;
use crossbeam_channel::{SendTimeoutError, Sender, TrySendError};
use serde::Serialize;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::time::{Duration, Instant};

/// One datagram as received, stamped with the kernel receive time.
#[derive(Debug, Clone)]
pub struct RawPacket {
    pub host_rx_ns: u64,
    pub sensor_ts_ns: u64,
    /// 0 unknown, 1 unsynced, 2 PTP.
    pub sync: u8,
    /// 0 = hesai_point.
    pub kind: u8,
    pub payload: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub enum SyncState {
    Unknown,
    Unsynced,
    PtpLocked { offset_ns: i64 },
    PtpSynced,
}

#[derive(Debug, Clone, Serialize)]
pub struct SensorStatus {
    pub connected: bool,
    pub packets: u64,
    pub malformed: u64,
    pub lost: u64,
    pub loss_exact: bool,
    pub sync: SyncState,
    pub last_rx_ns: u64,
    /// Actual SO_RCVBUF after the kernel's clamp (0 before start).
    pub rcvbuf_actual: usize,
    /// Total time the receive thread spent blocked on a full channel (consumer stall).
    pub stalled_ns: u64,
}

pub trait Sensor: Send {
    fn id(&self) -> &str;
    fn start(&mut self, tx: crossbeam_channel::Sender<RawPacket>) -> anyhow::Result<()>;
    fn stop(&mut self);
    fn status(&self) -> SensorStatus;
    fn meta(&self) -> SensorMeta;
}

/// Send `pkt`, blocking on a full channel (never drop recorded data), adding the wait to `stalled_ns`
/// and still noticing `stop`. Returns false when the receive thread should exit (stopped or consumer gone).
pub fn send_blocking(tx: &Sender<RawPacket>, pkt: RawPacket, stop: &AtomicBool, stalled_ns: &AtomicU64) -> bool {
    // Fast path untimed, so `stalled_ns` counts only time actually blocked on a full channel.
    let mut pkt = match tx.try_send(pkt) {
        Ok(()) => return true,
        Err(TrySendError::Disconnected(_)) => return false,
        Err(TrySendError::Full(p)) => p,
    };
    loop {
        let t = Instant::now();
        let r = tx.send_timeout(pkt, Duration::from_millis(200));
        stalled_ns.fetch_add(t.elapsed().as_nanos() as u64, Relaxed);
        match r {
            Ok(()) => return true,
            Err(SendTimeoutError::Disconnected(_)) => return false,
            Err(SendTimeoutError::Timeout(_)) if stop.load(Relaxed) => return false,
            Err(SendTimeoutError::Timeout(p)) => pkt = p,
        }
    }
}
