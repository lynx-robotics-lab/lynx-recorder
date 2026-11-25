use std::fs::{File, OpenOptions};
use std::io::{self, BufWriter, Write};
use std::path::Path;

/// First 8 bytes of every `.rpk` file.
pub const MAGIC: &[u8; 8] = b"RIGPK001";

/// Wire header, 20 bytes little-endian:
/// `[u64 host_rx_ns][u64 sensor_ts_ns][u8 sync][u8 kind][u16 len]`.
/// sync: 0 unknown, 1 unsynced, 2 PTP. kind: 0 hesai_point, 1 livox_point, 2 livox_imu.
#[derive(Clone, Copy, Debug)]
pub struct RecHeader {
    pub host_rx_ns: u64,
    pub sensor_ts_ns: u64,
    pub sync: u8,
    pub kind: u8,
    /// Ignored by `append`: the written length is always `payload.len()`.
    pub len: u16,
}

pub struct StreamWriter {
    w: BufWriter<File>,
    packets: u64,
    bytes: u64,
}

impl StreamWriter {
    /// Fails if `path` already exists.
    pub fn create(path: &Path) -> io::Result<Self> {
        let f = OpenOptions::new().write(true).create_new(true).open(path)?;
        let mut w = BufWriter::with_capacity(1 << 20, f);
        w.write_all(MAGIC)?;
        Ok(Self { w, packets: 0, bytes: MAGIC.len() as u64 })
    }

    /// Returns the byte offset of the record's header in the file.
    pub fn append(&mut self, h: RecHeader, payload: &[u8]) -> io::Result<u64> {
        let len = u16::try_from(payload.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "payload exceeds u16::MAX"))?;
        let mut hdr = [0u8; 20];
        hdr[0..8].copy_from_slice(&h.host_rx_ns.to_le_bytes());
        hdr[8..16].copy_from_slice(&h.sensor_ts_ns.to_le_bytes());
        hdr[16] = h.sync;
        hdr[17] = h.kind;
        hdr[18..20].copy_from_slice(&len.to_le_bytes());
        let off = self.bytes;
        self.w.write_all(&hdr)?;
        self.w.write_all(payload)?;
        self.packets += 1;
        self.bytes += 20 + payload.len() as u64;
        Ok(off)
    }

    /// Flush the buffer and `fdatasync` the file.
    pub fn flush_sync(&mut self) -> io::Result<()> {
        self.w.flush()?;
        self.w.get_ref().sync_data()
    }

    pub fn packets(&self) -> u64 {
        self.packets
    }

    /// File size including `MAGIC` (buffered bytes included).
    pub fn bytes(&self) -> u64 {
        self.bytes
    }
}
