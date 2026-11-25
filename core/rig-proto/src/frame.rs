//! Frame assembly: Hesai by azimuth split, Livox by PTP-aligned period index.
use crate::HesaiPacket;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameMark {
    pub frame_no: u64,
    pub start_ns: u64,
}

pub struct HesaiFramer {
    split_cdeg: u16,
    last_az: Option<u16>,
    frame_no: u64,
}

impl HesaiFramer {
    pub fn new(split_cdeg: u16) -> Self {
        Self { split_cdeg, last_az: None, frame_no: 0 }
    }

    pub fn frame_no(&self) -> u64 {
        self.frame_no
    }

    /// Returns `Some` when this packet starts a new frame (never on the first packet).
    pub fn push(&mut self, p: &HesaiPacket) -> Option<FrameMark> {
        let az = p.blocks[0].azimuth_cdeg;
        let s = self.split_cdeg;
        let prev = self.last_az.replace(az)?;
        // Upward crossing of `s`, directly or across the 36000 wrap.
        let crossed = (prev < s && s <= az) || (az < prev && (prev < s || s <= az));
        crossed.then(|| {
            self.frame_no += 1;
            FrameMark { frame_no: self.frame_no, start_ns: p.sensor_ts_ns }
        })
    }
}

pub struct LivoxFramer {
    period_ns: u64,
    cur: Option<u64>,
    frame_no: u64,
}

impl LivoxFramer {
    pub fn new(period_ns: u64) -> Self {
        Self { period_ns: period_ns.max(1), cur: None, frame_no: 0 }
    }

    pub fn frame_no(&self) -> u64 {
        self.frame_no
    }

    /// Returns `Some` when the period index changes (also if time goes backwards).
    pub fn push(&mut self, sensor_ts_ns: u64) -> Option<FrameMark> {
        let idx = sensor_ts_ns / self.period_ns;
        let prev = self.cur.replace(idx)?;
        (prev != idx).then(|| {
            self.frame_no += 1;
            FrameMark { frame_no: self.frame_no, start_ns: idx * self.period_ns }
        })
    }
}
