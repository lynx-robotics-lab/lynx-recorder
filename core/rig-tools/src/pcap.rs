//! Minimal classic-pcap reader/writer (Ethernet / IPv4 / UDP only).
use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::net::Ipv4Addr;
use std::path::Path;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UdpDatagram {
    pub ts_ns: u64,
    pub src: Ipv4Addr,
    pub src_port: u16,
    pub dst_port: u16,
    pub payload: Vec<u8>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PcapStats {
    /// Complete pcap records read.
    pub frames: u64,
    /// Records delivered as UDP datagrams.
    pub udp: u64,
    /// Records that were not whole, unfragmented IPv4/UDP.
    pub skipped: u64,
}

fn bad(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.to_string())
}

fn be16(b: &[u8], o: usize) -> u16 {
    u16::from_be_bytes([b[o], b[o + 1]])
}

/// `None` = skip (non-IPv4/UDP, fragment, truncated).
fn parse_frame(f: &[u8]) -> Option<(Ipv4Addr, u16, u16, &[u8])> {
    let mut l3 = 14;
    if f.len() < l3 + 2 {
        return None;
    }
    let mut et = be16(f, 12);
    if et == 0x8100 {
        l3 = 18;
        if f.len() < l3 {
            return None;
        }
        et = be16(f, 16);
    }
    if et != 0x0800 || f.len() < l3 + 20 || f[l3] >> 4 != 4 {
        return None;
    }
    let ihl = (f[l3] & 0x0f) as usize * 4;
    let frag = be16(f, l3 + 6);
    if ihl < 20 || frag & 0x3fff != 0 || f[l3 + 9] != 17 {
        return None; // 0x3fff = MF flag + fragment offset
    }
    let u = l3 + ihl;
    if f.len() < u + 8 {
        return None;
    }
    let udp_len = be16(f, u + 4) as usize;
    if udp_len < 8 || f.len() < u + udp_len {
        return None;
    }
    let src = Ipv4Addr::new(f[l3 + 12], f[l3 + 13], f[l3 + 14], f[l3 + 15]);
    Some((src, be16(f, u), be16(f, u + 2), &f[u + 8..u + udp_len]))
}

/// Streams every UDP datagram of a classic pcap to `f` in file order.
/// A truncated final record (e.g. capture killed with Ctrl+C) ends iteration cleanly.
pub fn for_each_udp(path: &Path, mut f: impl FnMut(UdpDatagram)) -> io::Result<PcapStats> {
    let mut r = BufReader::with_capacity(4 << 20, File::open(path)?);
    let mut gh = [0u8; 24];
    r.read_exact(&mut gh)?;
    let ns = match gh[..4] {
        [0xd4, 0xc3, 0xb2, 0xa1] => false,
        [0x4d, 0x3c, 0xb2, 0xa1] => true,
        _ => return Err(bad("not a little-endian classic pcap")),
    };
    if u32::from_le_bytes(gh[20..24].try_into().unwrap()) != 1 {
        return Err(bad("pcap linktype is not Ethernet"));
    }
    // Reject absurd lengths (corrupt header): bounded by the file's snaplen, with a floor for bogus snaplen values.
    let max_incl = (u32::from_le_bytes(gh[16..20].try_into().unwrap()) as u64).max(262_144);
    let mut st = PcapStats::default();
    let mut buf = Vec::new();
    loop {
        let mut rh = [0u8; 16];
        match r.read_exact(&mut rh) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
        let sec = u32::from_le_bytes(rh[0..4].try_into().unwrap()) as u64;
        let frac = u32::from_le_bytes(rh[4..8].try_into().unwrap()) as u64;
        let incl = u32::from_le_bytes(rh[8..12].try_into().unwrap()) as u64;
        if incl > max_incl {
            return Err(bad("pcap record length exceeds snaplen (corrupt file?)"));
        }
        // `incl` is bounded above, so a corrupt length cannot buffer more than max(snaplen, 256 KiB).
        buf.clear();
        if (&mut r).take(incl).read_to_end(&mut buf)? as u64 != incl {
            break;
        }
        st.frames += 1;
        match parse_frame(&buf) {
            Some((src, src_port, dst_port, payload)) => {
                st.udp += 1;
                let ts_ns = sec * 1_000_000_000 + if ns { frac } else { frac * 1000 };
                f(UdpDatagram { ts_ns, src, src_port, dst_port, payload: payload.to_vec() });
            }
            None => st.skipped += 1,
        }
    }
    Ok(st)
}

/// Loads everything into memory; for tests and small files only (use `for_each_udp` on real captures).
pub fn read_pcap(path: &Path) -> io::Result<Vec<UdpDatagram>> {
    let mut v = Vec::new();
    for_each_udp(path, |d| v.push(d))?;
    Ok(v)
}

/// Writes a classic microsecond pcap (timestamps truncated to µs). IPv4 checksum is left zero.
pub fn write_pcap(path: &Path, dgrams: &[UdpDatagram]) -> io::Result<()> {
    let mut w = BufWriter::new(File::create(path)?);
    w.write_all(&[0xd4, 0xc3, 0xb2, 0xa1, 2, 0, 4, 0])?;
    w.write_all(&[0; 8])?;
    w.write_all(&65535u32.to_le_bytes())?;
    w.write_all(&1u32.to_le_bytes())?;
    for d in dgrams {
        let udp_len = u16::try_from(d.payload.len() + 8).map_err(|_| bad("payload too large for UDP"))?;
        let ip_len = udp_len.checked_add(20).ok_or_else(|| bad("payload too large for IPv4"))?;
        let frame_len = 14 + ip_len as u32;
        w.write_all(&((d.ts_ns / 1_000_000_000) as u32).to_le_bytes())?;
        w.write_all(&((d.ts_ns / 1000 % 1_000_000) as u32).to_le_bytes())?;
        w.write_all(&frame_len.to_le_bytes())?;
        w.write_all(&frame_len.to_le_bytes())?;
        w.write_all(&[0; 12])?; // MACs
        w.write_all(&[0x08, 0x00, 0x45, 0])?;
        w.write_all(&ip_len.to_be_bytes())?;
        w.write_all(&[0, 0, 0x40, 0, 64, 17, 0, 0])?; // id, DF, ttl, UDP, checksum
        w.write_all(&d.src.octets())?;
        w.write_all(&[192, 168, 1, 100])?;
        w.write_all(&d.src_port.to_be_bytes())?;
        w.write_all(&d.dst_port.to_be_bytes())?;
        w.write_all(&udp_len.to_be_bytes())?;
        w.write_all(&[0, 0])?;
        w.write_all(&d.payload)?;
    }
    w.flush()
}
