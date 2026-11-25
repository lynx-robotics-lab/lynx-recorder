//! Livox control protocol framing. Layout verified against Livox's own SDK traffic in golden.pcap:
//! sof 0xAA, version 0, u16 length (whole frame), u32 seq, u16 cmd_id, u8 cmd_type (0 request, 1 ack),
//! u8 sender_type (0 host, 1 lidar), 6 reserved, u16 crc16 (over the first 18 bytes), u32 crc32 (over data, 0 if
//! none), data. All little-endian.
use crc::{Crc, CRC_16_IBM_3740, CRC_32_ISO_HDLC};
use rig_proto::ProtoError;

const HEADER: usize = 24;
const C16: Crc<u16> = Crc::<u16>::new(&CRC_16_IBM_3740); // a.k.a. CRC-16/CCITT-FALSE
const C32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// Discovery (search) command.
pub const CMD_DISCOVER: u16 = 0x0000;
/// Set a list of key/value parameters.
pub const CMD_SET: u16 = 0x0100;
/// Query a list of keys.
pub const CMD_QUERY: u16 = 0x0101;

pub fn crc16(b: &[u8]) -> u16 {
    C16.checksum(b)
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CtrlFrame {
    pub seq: u32,
    pub cmd_id: u16,
    pub cmd_type: u8,
    pub sender_type: u8,
    pub data: Vec<u8>,
}

/// Host-to-lidar frame (`sender_type` 0).
pub fn ctrl_frame(seq: u32, cmd_id: u16, cmd_type: u8, data: &[u8]) -> Vec<u8> {
    ctrl_frame_ex(seq, cmd_id, cmd_type, 0, data)
}

pub fn ctrl_frame_ex(seq: u32, cmd_id: u16, cmd_type: u8, sender_type: u8, data: &[u8]) -> Vec<u8> {
    let mut f = Vec::with_capacity(HEADER + data.len());
    f.extend([0xAA, 0]);
    f.extend(((HEADER + data.len()) as u16).to_le_bytes());
    f.extend(seq.to_le_bytes());
    f.extend(cmd_id.to_le_bytes());
    f.extend([cmd_type, sender_type]);
    f.extend([0u8; 6]);
    f.extend(crc16(&f).to_le_bytes());
    f.extend(if data.is_empty() { 0 } else { C32.checksum(data) }.to_le_bytes());
    f.extend(data);
    f
}

pub fn parse_ctrl_frame(buf: &[u8]) -> Result<CtrlFrame, ProtoError> {
    if buf.len() < HEADER {
        return Err(ProtoError::Truncated);
    }
    if buf[0] != 0xAA {
        return Err(ProtoError::BadMagic);
    }
    let len = u16::from_le_bytes([buf[2], buf[3]]) as usize;
    if len < HEADER {
        return Err(ProtoError::WrongLength(len));
    }
    if len > buf.len() {
        return Err(ProtoError::Truncated);
    }
    let data = &buf[HEADER..len];
    let crc32 = u32::from_le_bytes(buf[20..24].try_into().unwrap());
    if crc16(&buf[..18]) != u16::from_le_bytes([buf[18], buf[19]]) || crc32 != if data.is_empty() { 0 } else { C32.checksum(data) } {
        return Err(ProtoError::BadCrc);
    }
    Ok(CtrlFrame {
        seq: u32::from_le_bytes(buf[4..8].try_into().unwrap()),
        cmd_id: u16::from_le_bytes([buf[8], buf[9]]),
        cmd_type: buf[10],
        sender_type: buf[11],
        data: data.to_vec(),
    })
}

/// Data of a `CMD_SET`: u16 key_num, u16 reserved, then (u16 key, u16 len, value)...
pub fn kv_set(pairs: &[(u16, Vec<u8>)]) -> Vec<u8> {
    let mut d = Vec::new();
    d.extend((pairs.len() as u16).to_le_bytes());
    d.extend([0u8; 2]);
    for (k, v) in pairs {
        d.extend(k.to_le_bytes());
        d.extend((v.len() as u16).to_le_bytes());
        d.extend(v);
    }
    d
}

/// Data of a `CMD_QUERY`: u16 key_num, u16 reserved, then u16 keys.
pub fn kv_query(keys: &[u16]) -> Vec<u8> {
    let mut d = Vec::new();
    d.extend((keys.len() as u16).to_le_bytes());
    d.extend([0u8; 2]);
    d.extend(keys.iter().flat_map(|k| k.to_le_bytes()));
    d
}
