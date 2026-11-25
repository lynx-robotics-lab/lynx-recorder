//! Regression fixtures: first matching UDP payloads from the real golden capture (rig, PTP-synced, stationary).
use rig_proto::*;

const H1262: &[u8] = include_bytes!("data/hesai_real_1262.bin");
const H1266: &[u8] = include_bytes!("data/hesai_real_1266.bin");
const LIVOX_PTS: &[u8] = include_bytes!("data/livox_real_points.bin");
const LIVOX_IMU: &[u8] = include_bytes!("data/livox_real_imu.bin");
const CSV: &str = include_str!("data/p40_correction.csv");

const DAY_START_NS: u64 = 1_795_564_800_000_000_000; // 2026-11-25T00:00:00Z
const DAY_END_NS: u64 = DAY_START_NS + 86_400_000_000_000; // 2026-11-26T00:00:00Z

fn range(p: &Point) -> f32 {
    (p.x * p.x + p.y * p.y + p.z * p.z).sqrt()
}

fn check_common(p: &HesaiPacket) {
    assert!((590..=610).contains(&p.motor_rpm), "rpm {}", p.motor_rpm);
    assert_eq!(p.return_mode, 0x39);
    assert!((DAY_START_NS..DAY_END_NS).contains(&p.sensor_ts_ns), "ts {}", p.sensor_ts_ns);
    assert!(p.blocks.iter().all(|b| b.azimuth_cdeg < 36000));
}

#[test]
fn real_hesai_1262_parses() {
    let p = parse_hesai(H1262).unwrap();
    assert_eq!(p.seq, None);
    check_common(&p);
}

#[test]
fn real_hesai_1266_parses() {
    let p = parse_hesai(H1266).unwrap();
    assert!(p.seq.is_some());
    check_common(&p);
}

#[test]
fn real_hesai_decodes_points() {
    let c = HesaiCorrection::from_csv(CSV).unwrap();
    let mut pts = Vec::new();
    decode_hesai(&parse_hesai(H1262).unwrap(), &c, &mut pts);
    assert!(pts.len() > 100, "{} points", pts.len());
    for p in &pts {
        let r = range(p);
        assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
        assert!(r > 0.05 && r < 200.0, "range {r}");
    }
}

#[test]
fn real_livox_points_parse() {
    let p = parse_livox(LIVOX_PTS).unwrap();
    assert_eq!((p.data_type, p.time_type), (1, 1));
    assert!(p.dot_num > 0);
    assert!((DAY_START_NS..DAY_END_NS).contains(&p.sensor_ts_ns), "ts {}", p.sensor_ts_ns);
    let mut pts = Vec::new();
    decode_livox_points(&p, &mut pts);
    assert!(!pts.is_empty());
    for q in &pts {
        assert!(q.x.is_finite() && q.y.is_finite() && q.z.is_finite());
        assert!(range(q) < 100.0, "range {}", range(q));
    }
}

#[test]
fn real_livox_imu_parses() {
    let p = parse_livox(LIVOX_IMU).unwrap();
    assert_eq!(p.data_type, 0);
    assert!((DAY_START_NS..DAY_END_NS).contains(&p.sensor_ts_ns), "ts {}", p.sensor_ts_ns);
    let s = decode_livox_imu(&p).unwrap();
    let g = (s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]).sqrt();
    assert!((0.8..=1.2).contains(&g), "|acc| {g}");
}
