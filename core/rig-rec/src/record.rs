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
    /// Set on the first I/O error; the stream then stops at the last good record.
    failed: bool,
}

fn poisoned() -> io::Error {
    io::Error::other("stream writer failed earlier")
}

impl StreamWriter {
    /// Fails if `path` already exists.
    pub fn create(path: &Path) -> io::Result<Self> {
        let f = OpenOptions::new().write(true).create_new(true).open(path)?;
        let mut w = Self::from_file(f, 1 << 20)?;
        // Durable header at once: a crash must not leave a 0-byte .rpk behind.
        w.flush_sync()?;
        Ok(w)
    }

    /// Test-only: a stream whose every real write fails with ENOSPC.
    #[cfg(all(test, target_os = "linux"))]
    pub(crate) fn full_for_test() -> Self {
        let f = OpenOptions::new().write(true).open("/dev/full").unwrap();
        Self::from_file(f, 1 << 20).unwrap()
    }

    fn from_file(f: File, cap: usize) -> io::Result<Self> {
        let mut w = BufWriter::with_capacity(cap, f);
        w.write_all(MAGIC)?;
        Ok(Self { w, packets: 0, bytes: MAGIC.len() as u64, failed: false })
    }

    /// Returns the byte offset of the record's header in the file.
    pub fn append(&mut self, h: RecHeader, payload: &[u8]) -> io::Result<u64> {
        let len = u16::try_from(payload.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "payload exceeds u16::MAX"))?;
        if self.failed {
            return Err(poisoned());
        }
        // One buffer, one write_all: a failure can't leave an orphan header between records.
        let mut rec = Vec::with_capacity(20 + payload.len());
        rec.extend_from_slice(&h.host_rx_ns.to_le_bytes());
        rec.extend_from_slice(&h.sensor_ts_ns.to_le_bytes());
        rec.push(h.sync);
        rec.push(h.kind);
        rec.extend_from_slice(&len.to_le_bytes());
        rec.extend_from_slice(payload);
        let off = self.bytes;
        if let Err(e) = self.w.write_all(&rec) {
            self.failed = true;
            return Err(e);
        }
        self.packets += 1;
        self.bytes += rec.len() as u64;
        Ok(off)
    }

    /// Flush the buffer and `fdatasync` the file.
    pub fn flush_sync(&mut self) -> io::Result<()> {
        if self.failed {
            return Err(poisoned());
        }
        let r = self.w.flush().and_then(|_| self.w.get_ref().sync_data());
        self.failed = r.is_err();
        r
    }

    pub fn packets(&self) -> u64 {
        self.packets
    }

    /// File size including `MAGIC` (buffered bytes included).
    pub fn bytes(&self) -> u64 {
        self.bytes
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;

    #[test]
    fn append_after_failure_is_rejected() {
        let f = OpenOptions::new().write(true).open("/dev/full").unwrap();
        // tiny buffer: MAGIC stays buffered, the first record forces a real write
        let mut w = StreamWriter::from_file(f, 16).unwrap();
        let h = RecHeader { host_rx_ns: 1, sensor_ts_ns: 2, sync: 0, kind: 0, len: 0 };
        
        let e = w.append(h, &[1, 2, 3]).unwrap_err();
        assert_eq!(e.raw_os_error(), Some(28)); // ENOSPC
        assert_eq!((w.packets(), w.bytes()), (0, 8));
        let e = w.append(h, &[1]).unwrap_err();
        assert_eq!(e.to_string(), "stream writer failed earlier");
        assert_eq!(w.flush_sync().unwrap_err().to_string(), "stream writer failed earlier");
        assert_eq!(w.packets(), 0);
    }
}
