//! The one table of recorded streams: file name, record `kind` and the UDP port the data arrives on.

pub const KIND_HESAI: u8 = 0;
pub const KIND_LIVOX_POINTS: u8 = 1;
pub const KIND_LIVOX_IMU: u8 = 2;
/// One sbgECom frame per record.
pub const KIND_SBG: u8 = 4;
/// ZED IMU, magnetometer and barometer samples. One stream per camera, `zed_<serial>_imu`: not in [`STREAMS`].
pub const KIND_ZED_IMU: u8 = 5;
/// ZED frame number, SVO index, exposure and image timestamp. One stream per camera, `zed_<serial>_frame`: not in [`STREAMS`].
pub const KIND_ZED_FRAME: u8 = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StreamDef {
    /// File stem: `<name>.rpk` / `<name>.idx`, and the key in `session.json` `streams`.
    pub name: &'static str,
    /// Record header `kind`.
    pub kind: u8,
    /// Host UDP destination port; `None` for serial and camera streams.
    pub port: Option<u16>,
}

pub const STREAMS: &[StreamDef] = &[
    StreamDef { name: "hesai", kind: KIND_HESAI, port: Some(2368) },
    StreamDef { name: "livox_points", kind: KIND_LIVOX_POINTS, port: Some(56301) },
    StreamDef { name: "livox_imu", kind: KIND_LIVOX_IMU, port: Some(56401) },
    StreamDef { name: "sbg", kind: KIND_SBG, port: None },
];

pub fn stream_by_kind(kind: u8) -> Option<&'static StreamDef> {
    STREAMS.iter().find(|s| s.kind == kind)
}

pub fn stream_by_name(name: &str) -> Option<&'static StreamDef> {
    STREAMS.iter().find(|s| s.name == name)
}
