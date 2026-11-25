use rig_proto::*;

const CSV: &str = include_str!("data/p40_correction.csv");

fn zero_corr() -> HesaiCorrection {
    HesaiCorrection { elevation_deg: [0.0; 40], azimuth_deg: [0.0; 40] }
}

fn packet(return_mode: u8, sensor_ts_ns: u64) -> HesaiPacket {
    let block = HesaiBlock { azimuth_cdeg: 0, dist_raw: [0; 40], refl: [0; 40] };
    HesaiPacket {
        blocks: std::array::from_fn(|_| block.clone()),
        motor_rpm: 600,
        return_mode,
        sensor_ts_ns,
        seq: None,
    }
}

#[test]
fn point_is_32_bytes() {
    assert_eq!(std::mem::size_of::<Point>(), 32);
}

#[test]
fn correction_parses_sdk_file() {
    let c = HesaiCorrection::from_csv(CSV).unwrap();
    assert_eq!(c.elevation_deg[0], 15.21);
    assert_eq!(c.azimuth_deg[0], -1.042);
}

#[test]
fn correction_accepts_lf_and_trailing_newline() {
    let lf = CSV.replace("\r\n", "\n") + "\n";
    assert_eq!(HesaiCorrection::from_csv(&lf).unwrap().elevation_deg[39], HesaiCorrection::from_csv(CSV).unwrap().elevation_deg[39]);
}

#[test]
fn correction_rejects_39_rows() {
    let short: String = CSV.lines().take(40).collect::<Vec<_>>().join("\r\n");
    assert!(matches!(HesaiCorrection::from_csv(&short), Err(ProtoError::BadCsv(_))));
}

#[test]
fn correction_rejects_bad_channel() {
    let bad = CSV.replacen("\r\n40,", "\r\n41,", 1);
    assert!(matches!(HesaiCorrection::from_csv(&bad), Err(ProtoError::BadCsv(_))));
}

#[test]
fn decode_geometry() {
    let mut p = packet(0x37, 1_000_000_000);
    p.blocks[0].azimuth_cdeg = 9000;
    p.blocks[0].dist_raw[0] = 250;
    p.blocks[0].refl[0] = 77;
    let mut out = Vec::new();
    decode_hesai(&p, &zero_corr(), &mut out);
    assert_eq!(out.len(), 1);
    let pt = &out[0];
    assert!((pt.x - 1.0).abs() < 1e-4, "x={}", pt.x);
    assert!(pt.y.abs() < 1e-4 && pt.z.abs() < 1e-4);
    assert_eq!((pt.intensity, pt.ring, pt.source), (77.0, 0, 0));
}

#[test]
fn decode_skips_zero_distance() {
    let mut out = Vec::new();
    decode_hesai(&packet(0x37, 1_000_000_000), &zero_corr(), &mut out);
    assert!(out.is_empty());
}

#[test]
fn decode_appends_without_clearing() {
    let mut p = packet(0x37, 1_000_000_000);
    p.blocks[0].dist_raw[0] = 250;
    let mut out = Vec::new();
    decode_hesai(&p, &zero_corr(), &mut out);
    decode_hesai(&p, &zero_corr(), &mut out);
    assert_eq!(out.len(), 2);
}

#[test]
fn decode_block_time_offsets_dual() {
    let ts = 10_000_000_000u64;
    let mut p = packet(RETURN_MODE_DUAL, ts);
    p.blocks[9].dist_raw[0] = 100;
    p.blocks[0].dist_raw[0] = 100;
    let mut out = Vec::new();
    decode_hesai(&p, &zero_corr(), &mut out);
    assert_eq!(out[0].t_ns as i64, ts as i64 - 28580 - 55560 * 4); // block 0
    assert_eq!(out[1].t_ns as i64, ts as i64 - 28580); // block 9
}

#[test]
fn decode_time_clamps_at_zero() {
    let mut p = packet(0x37, 0);
    p.blocks[0].dist_raw[0] = 100;
    let mut out = Vec::new();
    decode_hesai(&p, &zero_corr(), &mut out);
    assert_eq!(out[0].t_ns, 0);
}

#[test]
fn correction_rejects_duplicate_channel() {
    let dup = CSV.replacen("\r\n40,", "\r\n39,", 1);
    assert!(matches!(HesaiCorrection::from_csv(&dup), Err(ProtoError::BadCsv(_))));
}

#[test]
fn correction_parses_lidar_ptc_header() {
    let c = HesaiCorrection::from_csv(include_str!("data/p40_correction_ptc.csv")).unwrap();
    assert_eq!(c.elevation_deg[0], 14.999);
    assert_eq!(c.azimuth_deg[0], -1.042);
    let upper = CSV.replacen("Channel,Elevation,Azimuth", " LASER ID , elevation,Azimuth ", 1);
    assert!(HesaiCorrection::from_csv(&upper).is_ok());
}

#[test]
fn correction_rejects_non_finite() {
    for v in ["NaN", "inf", "-inf"] {
        let bad = CSV.replacen("15.21", v, 1);
        assert!(matches!(HesaiCorrection::from_csv(&bad), Err(ProtoError::BadCsv(_))), "{v}");
    }
}
