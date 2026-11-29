use rig_rec::SensorMeta;
use crossbeam_channel::{SendTimeoutError, Sender, TrySendError};
use serde::Serialize;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// One datagram as received, stamped with the kernel receive time.
#[derive(Debug, Clone)]
pub struct RawPacket {
    pub host_rx_ns: u64,
    pub sensor_ts_ns: u64,
    /// 0 unknown, 1 unsynced, 2 PTP.
    pub sync: u8,
    /// Record kind, see `rig_rec::STREAMS`.
    pub kind: u8,
    pub payload: Vec<u8>,
}

/// Serialized as an object, e.g. `{"state":"ptp_locked","offset_ns":120}` or `{"state":"unknown"}`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum SyncState {
    Unknown,
    Unsynced,
    PtpLocked { offset_ns: Option<i64> },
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
    /// Last raw PTP reading `(state, offset_ns)` from the sensor (Hesai CGI); `None` when the sensor
    /// has no such reading or the last poll failed.
    pub last_ptp: Option<(String, Option<i64>)>,
    /// Diagnostics since start (receive errors, short receive buffer, panicked threads). Sensors never print.
    pub errors: u64,
    /// The latest distinct diagnostics, oldest first, at most [`RECENT_ERRORS`].
    pub recent_errors: Vec<String>,
    /// Livox only: receive time of the latest point / IMU datagram (0 = none yet), so an outage of one
    /// stream shows while the other keeps `last_rx_ns` fresh. `None` (and absent in JSON) otherwise.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub points_last_rx_ns: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub imu_last_rx_ns: Option<u64>,
}

pub const RECENT_ERRORS: usize = 8;

/// Bounded diagnostics store behind `SensorStatus::errors` / `recent_errors`. A message equal to the
/// newest one is only counted, so an error repeating at 10 Hz cannot flush out the others.
#[derive(Default)]
pub struct ErrorLog {
    total: AtomicU64,
    recent: Mutex<VecDeque<String>>,
}

impl ErrorLog {
    pub fn push(&self, msg: impl Into<String>) {
        let msg = msg.into();
        self.total.fetch_add(1, Relaxed);
        let mut r = self.recent.lock().unwrap_or_else(|e| e.into_inner());
        if r.back() != Some(&msg) {
            if r.len() == RECENT_ERRORS {
                r.pop_front();
            }
            r.push_back(msg);
        }
    }

    pub fn total(&self) -> u64 {
        self.total.load(Relaxed)
    }

    pub fn recent(&self) -> Vec<String> {
        self.recent.lock().unwrap_or_else(|e| e.into_inner()).iter().cloned().collect()
    }
}

pub trait Sensor: Send {
    fn id(&self) -> &str;
    fn start(&mut self, tx: crossbeam_channel::Sender<RawPacket>) -> anyhow::Result<()>;
    fn stop(&mut self);
    fn status(&self) -> SensorStatus;
    fn meta(&self) -> SensorMeta;
    /// Sensor-specific status merged into its status-line entry (the SBG's GNSS and health); None for most.
    fn detail(&self) -> Option<serde_json::Value> {
        None
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn error_log_is_bounded_and_dedupes_repeats() {
        let l = ErrorLog::default();
        for _ in 0..100 {
            l.push("recv: boom");
        }
        assert_eq!((l.total(), l.recent()), (100, vec!["recv: boom".to_string()]));
        for i in 0..20 {
            l.push(format!("e{i}"));
        }
        let r = l.recent();
        assert_eq!(r.len(), RECENT_ERRORS);
        assert_eq!((r[0].as_str(), r[RECENT_ERRORS - 1].as_str()), ("e12", "e19"));
    }

    #[test]
    fn sync_state_serializes_as_object() {
        let j = |s: SyncState| serde_json::to_value(s).unwrap();
        assert_eq!(j(SyncState::Unknown), serde_json::json!({"state": "unknown"}));
        assert_eq!(j(SyncState::PtpSynced), serde_json::json!({"state": "ptp_synced"}));
        assert_eq!(j(SyncState::PtpLocked { offset_ns: Some(-5) }), serde_json::json!({"state": "ptp_locked", "offset_ns": -5}));
    }
}
