//! The one table of recorded streams: file name, record `kind` and the UDP port the data arrives on.

pub const KIND_HESAI: u8 = 0;
pub const KIND_LIVOX_POINTS: u8 = 1;
pub const KIND_LIVOX_IMU: u8 = 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StreamDef {
    /// File stem: `<name>.rpk` / `<name>.idx`, and the key in `session.json` `streams`.
    pub name: &'static str,
    /// Record header `kind`.
    pub kind: u8,
    /// Host UDP destination port.
    pub port: u16,
}

pub const STREAMS: &[StreamDef] = &[
    StreamDef { name: "hesai", kind: KIND_HESAI, port: 2368 },
    StreamDef { name: "livox_points", kind: KIND_LIVOX_POINTS, port: 56301 },
    StreamDef { name: "livox_imu", kind: KIND_LIVOX_IMU, port: 56401 },
];

pub fn stream_by_kind(kind: u8) -> Option<&'static StreamDef> {
    STREAMS.iter().find(|s| s.kind == kind)
}

pub fn stream_by_name(name: &str) -> Option<&'static StreamDef> {
    STREAMS.iter().find(|s| s.name == name)
}
