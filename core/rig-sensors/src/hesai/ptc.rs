use anyhow::{bail, ensure, Context, Result};
use rig_proto::HesaiCorrection;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::time::Duration;

const MAX_PAYLOAD: usize = 1 << 20;

/// Hesai PTC (TCP 9347): `[0x47, 0x74, cmd, 0, len_be32] + payload`; the reply echoes the
/// header with byte 3 = return code (0 = ok).
pub struct PtcClient(TcpStream);

impl PtcClient {
    pub fn connect(ip: Ipv4Addr, port: u16, timeout: Duration) -> Result<Self> {
        let s = TcpStream::connect_timeout(&SocketAddr::from((ip, port)), timeout).with_context(|| format!("ptc connect {ip}:{port}"))?;
        s.set_read_timeout(Some(timeout))?;
        s.set_write_timeout(Some(timeout))?;
        Ok(Self(s))
    }

    pub fn request(&mut self, cmd: u8, payload: &[u8]) -> Result<Vec<u8>> {
        let mut req = vec![0x47, 0x74, cmd, 0];
        req.extend((payload.len() as u32).to_be_bytes());
        req.extend(payload);
        self.0.write_all(&req)?;
        let mut h = [0u8; 8];
        self.0.read_exact(&mut h)?;
        ensure!(h[..2] == [0x47, 0x74] && h[2] == cmd, "bad PTC reply header {h:02x?}");
        let len = u32::from_be_bytes([h[4], h[5], h[6], h[7]]) as usize;
        ensure!(len <= MAX_PAYLOAD, "PTC payload too large: {len}");
        let mut body = vec![0u8; len];
        self.0.read_exact(&mut body)?;
        if h[3] != 0 {
            bail!("PTC cmd {cmd:#04x} failed with return code {}", h[3]);
        }
        Ok(body)
    }
}

/// Raw CSV text of the lidar's angle correction (PTC cmd 0x05).
pub fn get_correction_csv(ptc: &mut PtcClient) -> Result<String> {
    String::from_utf8(ptc.request(0x05, &[])?).context("correction is not UTF-8")
}

pub fn get_correction(ptc: &mut PtcClient) -> Result<HesaiCorrection> {
    Ok(HesaiCorrection::from_csv(&get_correction_csv(ptc)?)?)
}
