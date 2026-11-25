/// One lidar return. `source`: 0 = Hesai, 1 = Livox.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub t_ns: u64,
    pub ring: u16,
    pub tag: u8,
    pub source: u8,
}
