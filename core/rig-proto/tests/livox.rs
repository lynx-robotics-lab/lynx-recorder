use rig_proto::*;

const TS: u64 = 1_795_603_519_000_000_000;

fn header(data_type: u8, dot_num: u16, time_interval: u16) -> Vec<u8> {
    let mut b = vec![0u8; 36];
    b[0] = 0;
    b[3..5].copy_from_slice(&time_interval.to_le_bytes());
    b[5..7].copy_from_slice(&dot_num.to_le_bytes());
    b[7..9].copy_from_slice(&5u16.to_le_bytes());
    b[9] = 3;
    b[10] = data_type;
    b[11] = 1;
    b[28..36].copy_from_slice(&TS.to_le_bytes());
    b
}

fn high_packet() -> Vec<u8> {
    let mut b = header(LIVOX_DT_CART_HIGH, 96, 1000);
    for i in 0..96i32 {
        for v in [1000 + i, -2000, 300] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(&[50, 0]);
    }
    b
}

#[test]
fn livox_header_fields() {
    let buf = high_packet();
    let p = parse_livox(&buf).unwrap();
    assert_eq!(p.dot_num, 96);
    assert_eq!(p.udp_cnt, 5);
    assert_eq!(p.frame_cnt, 3);
    assert_eq!(p.data_type, LIVOX_DT_CART_HIGH);
    assert_eq!(p.time_type, 1);
    assert_eq!(p.time_interval_100ns, 1000);
    assert_eq!(p.sensor_ts_ns, TS);
    assert_eq!(p.data.len(), 96 * 14);
}

#[test]
fn livox_points_metres() {
    let buf = high_packet();
    let p = parse_livox(&buf).unwrap();
    let mut out = Vec::new();
    decode_livox_points(&p, &mut out);
    assert_eq!(out.len(), 96);
    let q = out[0];
    assert!((q.x - 1.0).abs() < 1e-6 && (q.y + 2.0).abs() < 1e-6 && (q.z - 0.3).abs() < 1e-6);
    assert_eq!((q.source, q.ring, q.tag, q.intensity), (1, 0, 0, 50.0));
}

#[test]
fn livox_point_time_spread() {
    let buf = high_packet();
    let p = parse_livox(&buf).unwrap();
    let mut out = Vec::new();
    decode_livox_points(&p, &mut out);
    assert_eq!(out[0].t_ns, TS);
    // integer step per point: 1000*100/96 = 1041 ns
    assert_eq!(out[95].t_ns, TS + 95 * (1000 * 100 / 96));
}

#[test]
fn livox_imu_decodes() {
    let mut b = header(LIVOX_DT_IMU, 1, 0);
    for v in [0.1f32, 0.2, 0.3, 0.0, 0.0, 1.0] {
        b.extend_from_slice(&v.to_le_bytes());
    }
    let p = parse_livox(&b).unwrap();
    let s = decode_livox_imu(&p).unwrap();
    assert_eq!(s.t_ns, TS);
    assert_eq!(s.gyro, [0.1, 0.2, 0.3]);
    assert_eq!(s.acc, [0.0, 0.0, 1.0]);
    // IMU packets yield no points
    let mut out = Vec::new();
    decode_livox_points(&p, &mut out);
    assert!(out.is_empty());
}

#[test]
fn livox_rejects_short() {
    assert_eq!(parse_livox(&[0u8; 20]).unwrap_err(), ProtoError::Truncated);
}

#[test]
fn livox_rejects_truncated_points() {
    let mut buf = high_packet();
    buf.truncate(buf.len() - 1);
    assert_eq!(parse_livox(&buf).unwrap_err(), ProtoError::Truncated);
}

#[test]
fn livox_low_format_skips_zero_and_appends() {
    let mut b = header(LIVOX_DT_CART_LOW, 2, 100);
    for v in [0i16, 0, 0] {
        b.extend_from_slice(&v.to_le_bytes());
    }
    b.extend_from_slice(&[9, 1]);
    for v in [100i16, -200, 30] {
        b.extend_from_slice(&v.to_le_bytes());
    }
    b.extend_from_slice(&[7, 2]);
    let p = parse_livox(&b).unwrap();
    let mut out = vec![Point { x: 9.0, y: 9.0, z: 9.0, intensity: 0.0, t_ns: 0, ring: 0, tag: 0, source: 0 }];
    decode_livox_points(&p, &mut out);
    assert_eq!(out.len(), 2);
    let q = out[1];
    assert!((q.x - 1.0).abs() < 1e-6 && (q.y + 2.0).abs() < 1e-6 && (q.z - 0.3).abs() < 1e-6);
    assert_eq!((q.tag, q.intensity, q.t_ns), (2, 7.0, TS + (100 * 100 / 2)));
}

#[test]
fn livox_zero_dot_num_is_empty() {
    let b = header(LIVOX_DT_CART_HIGH, 0, 1000);
    let p = parse_livox(&b).unwrap();
    let mut out = Vec::new();
    decode_livox_points(&p, &mut out);
    assert!(out.is_empty());
}

#[test]
fn livox_sync_code_maps_time_type() {
    use rig_proto::{livox_sync_code as code, LIVOX_SYNC_TOLERANCE_NS as TOL};
    let host = 1_795_603_519_000_000_000u64;
    assert_eq!(code(1, host - 1_200_000, host), 2); // truly synced: -1.2 ms
    assert_eq!(code(1, host - 43_000_000, host), 1); // PTP holdover, drifted: -43 ms
    assert_eq!(code(1, host + 11_000_000, host), 1); // +11 ms
    assert_eq!(code(1, host + TOL, host), 2); // boundary is inclusive
    assert_eq!(code(1, host - TOL - 1, host), 1);
    for tt in [0, 2, 9] {
        assert_eq!(code(tt, host, host), 1, "time_type {tt}");
    }
    assert_eq!(code(1, 0, 5_000_000), 1); // no sensor timestamp
}
