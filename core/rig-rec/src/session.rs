use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct Session {
    pub format: u32,
    pub app_version: String,
    pub name: String,
    pub created_utc: String,
    pub ended_utc: Option<String>,
    /// user | duration | disk_full | error | import
    pub stop_reason: Option<String>,
    pub clock_source: String,
    pub sensors: Vec<SensorMeta>,
    pub streams: BTreeMap<String, StreamMeta>,
    pub calibration: Option<serde_json::Value>,
    pub notes: String,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct SensorMeta {
    pub id: String,
    pub model: String,
    pub ip: String,
    pub firmware: Option<String>,
    pub settings: serde_json::Value,
    pub streams: Vec<String>,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct StreamMeta {
    pub file: String,
    pub kind: u8,
    pub packets: u64,
    pub bytes: u64,
}
