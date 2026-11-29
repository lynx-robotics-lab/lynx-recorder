//! Small synthetic session for UI tests: 3 s of Hesai (10 Hz, 50 packets per rotation), Livox points
//! (one packet per 2 ms) and Livox IMU (200 Hz), built from the real packet fixtures re-stamped from
//! a start time. Written as a pcap, then converted like `rig-pcap2rec`, plus `hesai_correction.dat`.
//!
//! usage: mini_session <out_dir> [--gap] [--livox-boot] [--start-ns N]
//! `--gap` drops all Livox packets in [0.5 s, 2.5 s). `--livox-boot` stamps Livox packets with time since a boot
//! 60 s before the start (an unsynced Livox), not UTC. Prints the pcap path, then the session dir.
use chrono::{DateTime, Datelike, Timelike};
use rig_rec::{HESAI_CORRECTION_FILE, STREAMS};
use rig_tools::convert::convert;
use rig_tools::pcap::{write_pcap, UdpDatagram};
use std::net::Ipv4Addr;
use std::path::Path;

const HESAI: &[u8] = include_bytes!("../../rig-proto/tests/data/hesai_real_1266.bin");
const LIVOX_PTS: &[u8] = include_bytes!("../../rig-proto/tests/data/livox_real_points.bin");
const LIVOX_IMU: &[u8] = include_bytes!("../../rig-proto/tests/data/livox_real_imu.bin");
const CORRECTION: &[u8] = include_bytes!("../../rig-proto/tests/data/p40_correction.csv");

const MS: u64 = 1_000_000;
const DURATION: u64 = 3_000 * MS;
const LATENCY: u64 = 300_000; // host receive = sensor time + 0.3 ms: Livox counts as PTP-synced
const TAIL: usize = 1240;
const PKTS_PER_REV: u64 = 50;

fn hesai(j: u64, ts: u64) -> Vec<u8> {
    let mut b = HESAI.to_vec();
    let step = 36_000 / PKTS_PER_REV; // cdeg per packet
    let base = ((j + PKTS_PER_REV / 2) % PKTS_PER_REV) * step; // start mid-rotation: frame 0 is partial
    for blk in 0..10 {
        let az = (base + (blk as u64 / 2) * step / 5) as u16; // dual return: blocks come in pairs
        b[blk * 124 + 2..blk * 124 + 4].copy_from_slice(&az.to_le_bytes());
    }
    let t = DateTime::from_timestamp((ts / 1_000_000_000) as i64, 0).unwrap();
    b[TAIL + 10..TAIL + 14].copy_from_slice(&((ts / 1000 % 1_000_000) as u32).to_le_bytes());
    let utc = [t.year() - 2000, t.month() as i32, t.day() as i32, t.hour() as i32, t.minute() as i32, t.second() as i32];
    for (i, v) in utc.iter().enumerate() {
        b[TAIL + 16 + i] = *v as u8;
    }
    b[1262..1266].copy_from_slice(&(j as u32).to_le_bytes());
    b
}

fn livox(src: &[u8], n: u64, ts: u64) -> Vec<u8> {
    let mut b = src.to_vec();
    b[7..9].copy_from_slice(&(n as u16).to_le_bytes()); // udp_cnt
    b[28..36].copy_from_slice(&ts.to_le_bytes());
    b
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let out = Path::new(a.first().expect("usage: mini_session <out_dir> [--gap] [--start-ns N]"));
    let gap = a.iter().any(|s| s == "--gap");
    let boot = a.iter().any(|s| s == "--livox-boot");
    let start: u64 = a.iter().position(|s| s == "--start-ns").map_or(1_795_608_000_000_000_000, |i| a[i + 1].parse().unwrap());
    let in_gap = |t: u64| gap && (500 * MS..2_500 * MS).contains(&(t - start));
    let livox_ts = |t: u64| if boot { t - start + 60_000 * MS } else { t };
    let port = |name: &str| STREAMS.iter().find(|s| s.name == name).unwrap().port.unwrap();
    let dg = |src: [u8; 4], name: &str, ts: u64, payload: Vec<u8>| UdpDatagram {
        ts_ns: ts + LATENCY,
        src: Ipv4Addr::from(src),
        src_port: 10_000,
        dst_port: port(name),
        payload,
    };

    let mut d = Vec::new();
    let hesai_period = 100 * MS / PKTS_PER_REV;
    for j in 0..DURATION / hesai_period {
        let ts = start + j * hesai_period;
        d.push(dg([192, 168, 1, 201], "hesai", ts, hesai(j, ts)));
    }
    for j in 0..DURATION / (2 * MS) {
        let ts = start + j * 2 * MS;
        if !in_gap(ts) {
            d.push(dg([192, 168, 1, 3], "livox_points", ts, livox(LIVOX_PTS, j, livox_ts(ts))));
        }
    }
    for j in 0..DURATION / (5 * MS) {
        let ts = start + j * 5 * MS;
        if !in_gap(ts) {
            d.push(dg([192, 168, 1, 3], "livox_imu", ts, livox(LIVOX_IMU, j, livox_ts(ts))));
        }
    }
    d.sort_by_key(|x| x.ts_ns);

    std::fs::create_dir_all(out).unwrap();
    let name = match (gap, boot) {
        (true, _) => "mini_gap",
        (false, true) => "mini_boot",
        (false, false) => "mini",
    };
    let pcap = out.join(format!("{name}.pcap"));
    write_pcap(&pcap, &d).unwrap();
    let s = convert(&pcap, out, name).unwrap();
    std::fs::write(s.dir.join(HESAI_CORRECTION_FILE), CORRECTION).unwrap();
    println!("{}", pcap.display());
    println!("{}", s.dir.display());
}
