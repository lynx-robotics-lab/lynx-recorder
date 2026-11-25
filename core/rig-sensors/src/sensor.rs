use rig_rec::SensorMeta;
use serde::Serialize;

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
