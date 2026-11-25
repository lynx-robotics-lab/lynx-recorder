//! Minimal `.npy` v1.0 writer: 1-D little-endian arrays (`<f4`, `<u8`, `<i8`).
use std::io::{self, Write};
use std::path::Path;

fn write<const N: usize, T: Copy>(path: &Path, descr: &str, v: &[T], bytes: impl Fn(T) -> [u8; N]) -> io::Result<()> {
    let mut w = io::BufWriter::new(std::fs::File::create(path)?);
    w.write_all(&header(descr, v.len()))?;
    for &x in v {
        w.write_all(&bytes(x))?;
    }
    w.flush()
}

pub fn write_f32(path: &Path, v: &[f32]) -> io::Result<()> {
    write(path, "<f4", v, f32::to_le_bytes)
}

pub fn write_u64(path: &Path, v: &[u64]) -> io::Result<()> {
    write(path, "<u8", v, u64::to_le_bytes)
}

pub fn write_i64(path: &Path, v: &[i64]) -> io::Result<()> {
    write(path, "<i8", v, i64::to_le_bytes)
}

/// Magic, version 1.0, u16 header length, dict padded with spaces and `\n` so that the
/// total header length is a multiple of 64.
fn header(descr: &str, len: usize) -> Vec<u8> {
    let mut d = format!("{{'descr': '{descr}', 'fortran_order': False, 'shape': ({len},), }}");
    let pad = (64 - (10 + d.len() + 1) % 64) % 64;
    d.push_str(&" ".repeat(pad));
    d.push('\n');
    let mut h = b"\x93NUMPY\x01\x00".to_vec();
    h.extend_from_slice(&(d.len() as u16).to_le_bytes());
    h.extend_from_slice(d.as_bytes());
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn npy_header_valid() {
        for (descr, len) in [("<f4", 0), ("<f4", 12345), ("<u8", 7), ("<i8", 1_000_000_000)] {
            let h = header(descr, len);
            assert_eq!(&h[..8], b"\x93NUMPY\x01\x00");
            assert_eq!(h.len() % 64, 0);
            assert_eq!(h.len(), 10 + u16::from_le_bytes([h[8], h[9]]) as usize);
            let s = std::str::from_utf8(&h[10..]).unwrap();
            assert!(s.contains(&format!("'descr': '{descr}'")) && s.contains(&format!("({len},)")) && s.ends_with('\n'));
        }
    }

    #[test]
    fn npy_round_trip_bytes() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("a.npy");
        write_u64(&p, &[1, u64::MAX]).unwrap();
        let b = std::fs::read(&p).unwrap();
        let n = b.len();
        assert_eq!(n, 128 + 16);
        assert_eq!(&b[n - 8..], &u64::MAX.to_le_bytes());
    }
}
