use anyhow::{anyhow, bail, Context, Result};
use percent_encoding::{utf8_percent_encode, NON_ALPHANUMERIC};
use serde_json::Value;
use std::time::Duration;

/// Hesai web CGI (HTTP port 80). `base` is e.g. `http://192.168.1.201`.
pub struct HesaiCgi {
    base: String,
    agent: ureq::Agent,
}

impl HesaiCgi {
    pub fn new(base: String) -> Self {
        let agent = ureq::AgentBuilder::new().timeout(Duration::from_secs(2)).build();
        Self { base, agent }
    }

    /// GET `/pandar.cgi?{query}`, parse JSON and require `Head.ErrorCode == "0"`.
    fn call(&self, query: &str) -> Result<Value> {
        let url = format!("{}/pandar.cgi?{query}", self.base);
        let body = self.agent.get(&url).call().map_err(|e| anyhow!("CGI {query}: {e}"))?.into_string()?;
        let v: Value = serde_json::from_str(&body).with_context(|| format!("CGI {query}: bad JSON"))?;
        match &v["Head"]["ErrorCode"] {
            Value::String(s) if s == "0" => Ok(v),
            Value::Number(n) if n.as_i64() == Some(0) => Ok(v),
            c => bail!("CGI {query}: ErrorCode {c} ({})", v["Head"]["Message"]),
        }
    }

    pub fn lidar_config(&self) -> Result<Value> {
        self.call("action=get&object=lidar_config")
    }

    pub fn device_info(&self) -> Result<Value> {
        self.call("action=get&object=device_info")
    }

    /// `("Tracking", Some(-237250))` from `"Tracking (offset: -237250 ns)"`; other states have no offset.
    pub fn ptp_status(&self) -> Result<(String, Option<i64>)> {
        let v = self.lidar_config()?;
        let s = v["Body"]["PTPStatus"].as_str().ok_or_else(|| anyhow!("no Body.PTPStatus"))?;
        Ok(parse_ptp_status(s))
    }

    pub fn set_clock_source_ptp(&self) -> Result<()> {
        self.call("action=set&object=lidar&key=clock_source&value=1").map(drop)
    }

    pub fn set_sync_angle(&self, enable: bool, deg: u16) -> Result<()> {
        // The lidar rejects the unencoded JSON (ErrorCode 2).
        let json = format!(r#"{{"sync":{},"syncAngle":{deg}}}"#, enable as u8);
        self.call(&format!("action=set&object=lidar_sync&key=sync_angle&value={}", utf8_percent_encode(&json, NON_ALPHANUMERIC))).map(drop)
    }

    pub fn set_udp_sequence(&self, on: bool) -> Result<()> {
        self.call(&format!("action=set&object=lidar&key=udp_sequence&value={}", on as u8)).map(drop)
    }
}

fn parse_ptp_status(s: &str) -> (String, Option<i64>) {
    let state = s.split('(').next().unwrap_or(s).trim().to_string();
    let offset = s.split("offset:").nth(1).and_then(|r| r.split_whitespace().next()).and_then(|n| n.parse().ok());
    (state, offset)
}
