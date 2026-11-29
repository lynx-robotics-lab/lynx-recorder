//! sbgECom framer + decoders on a real 60 s Ellipse-D capture (921600 baud).
use rig_proto::sbg::*;
use std::collections::BTreeMap;

const CAP: &[u8] = include_bytes!("../../../fixtures/sbg/ellipse_d_921600_60s.bin");

fn frames() -> (Vec<Frame>, Framer) {
    let mut f = Framer::new();
    let v = f.push(CAP);
    (v, f)
}

fn last(frames: &[Frame], msg: u8) -> Log {
    let fr = frames.iter().rev().find(|f| f.class == 0 && f.id == msg).unwrap();
    decode(0, msg, &fr.payload).unwrap()
}

#[test]
fn crc_check_value() {
    assert_eq!(crc16(b"123456789"), 0x2189);
    // Spike vector: 27 zero bytes as msg 1 / class 0.
    let f = encode_frame(0, 1, &[0; 27]);
    assert_eq!(&f[..6], &[0xFF, 0x5A, 1, 0, 27, 0]);
    assert_eq!(&f[33..], &[0x66, 0xDC, 0x33]);
}

#[test]
fn counts_and_no_errors() {
    let (v, f) = frames();
    assert_eq!((f.crc_errors, f.bad_etx, f.resync_bytes), (0, 0, 0));
    let mut n: BTreeMap<(u8, usize), usize> = BTreeMap::new();
    let mut by_id: BTreeMap<u8, usize> = BTreeMap::new();
    for fr in &v {
        assert_eq!(fr.class, 0);
        *by_id.entry(fr.id).or_default() += 1;
        if fr.id != 31 && fr.id != 50 {
            *n.entry((fr.id, fr.payload.len())).or_default() += 1;
        }
    }
    let want = [
        ((1, 27), 60), ((2, 33), 60), ((6, 40), 600), ((8, 72), 600), ((13, 44), 300),
        ((14, 62), 300), ((15, 32), 300), ((44, 32), 600),
    ];
    assert_eq!(n, BTreeMap::from(want));
    assert_eq!(by_id[&50], 60);
    assert!((235..=245).contains(&by_id[&31]), "raw {}", by_id[&31]);
}

#[test]
fn last_values() {
    let (v, _) = frames();
    let Log::GnssPos(p) = last(&v, id::GPS1_POS) else { panic!() };
    assert_eq!((p.status, p.fix_type), (1, FixType::NoSolution));
    assert!(!p.is_valid_fix());
    assert!((p.lat - 23.7731345).abs() < 1e-6 && (p.lon - 90.424496).abs() < 1e-6, "{p:?}");
    assert_eq!((p.num_sv_used, p.num_sv_tracked), (Some(5), Some(7)));
    assert_eq!(p.status_ext, Some(0x222));
    assert_eq!((p.interference, p.spoofing), (Some(2), Some(2)));

    let Log::GnssHdt(h) = last(&v, id::GPS1_HDT) else { panic!() };
    assert_eq!(h.status, 1);
    assert!(!h.baseline_valid);
    assert_eq!((h.num_sv_tracked, h.num_sv_used), (Some(12), Some(7)));

    let Log::Utc(u) = last(&v, id::UTC) else { panic!() };
    assert_eq!((u.clock_state, u.utc_status), (1, 0));
    assert!(!u.is_good_anchor());

    let Log::Status(s) = last(&v, id::STATUS) else { panic!() };
    assert_eq!(s.general_status, 0b111_1111);

    let Log::GnssSat(s) = last(&v, id::GPS1_SAT) else { panic!() };
    assert_eq!(s.sats.len(), 5);
    assert!(s.sats.iter().all(|x| !x.signals.is_empty()));
    assert!(s.sats.iter().flat_map(|x| &x.signals).all(|g| g.snr.is_some_and(|v| v <= 70)));
}

#[test]
fn every_frame_decodes_and_sat_consumes_payload() {
    let (v, _) = frames();
    for fr in v.iter().filter(|f| f.id != 31) {
        assert!(decode(fr.class, fr.id, &fr.payload).is_some(), "id {}", fr.id);
    }
    // 9-byte SAT frames are empty lists; others must be consumed exactly by sat*7 + sig*3.
    for fr in v.iter().filter(|f| f.id == 50) {
        let Log::GnssSat(s) = decode(0, 50, &fr.payload).unwrap() else { panic!() };
        let used = 9 + s.sats.iter().map(|x| 7 + 3 * x.signals.len()).sum::<usize>();
        assert_eq!(used, fr.payload.len());
    }
}

#[test]
fn imu_short_gravity_and_rest_gyro() {
    let (v, _) = frames();
    let (mut a, mut g, mut n) = (0.0, 0.0, 0.0);
    let mut prev = None;
    for fr in v.iter().filter(|f| f.id == id::IMU_SHORT) {
        let Log::ImuShort(i) = decode(0, 44, &fr.payload).unwrap() else { panic!() };
        a += i.accel.iter().map(|x| x * x).sum::<f64>().sqrt();
        g += i.gyro.iter().map(|x| x * x).sum::<f64>().sqrt();
        n += 1.0;
        if let Some(p) = prev {
            let d = us_delta(p, i.time_stamp);
            assert!((90_000..110_000).contains(&d), "dt {d}"); // 10 Hz
        }
        prev = Some(i.time_stamp);
        assert!((10.0..60.0).contains(&(i.temp_c as f64)), "temp {}", i.temp_c);
    }
    let (a, g) = (a / n, g / n);
    assert!((a - 9.81).abs() < 0.3, "|accel| {a}");
    assert!(g < 0.05, "|gyro| {g}");
}

#[test]
fn ekf_euler_finite() {
    let (v, _) = frames();
    for fr in v.iter().filter(|f| f.id == id::EKF_EULER) {
        let Log::EkfEuler(e) = decode(0, 6, &fr.payload).unwrap() else { panic!() };
        assert!([e.roll, e.pitch, e.yaw, e.roll_std, e.pitch_std, e.yaw_std].iter().all(|x| x.is_finite()));
        assert!(e.roll.abs() <= 3.2 && e.pitch.abs() <= 1.6 && e.yaw.abs() <= 3.2);
    }
}

#[test]
fn ekf_nav_and_vel_sane() {
    let (v, _) = frames();
    let Log::EkfNav(n) = last(&v, id::EKF_NAV) else { panic!() };
    assert!((-90.0..=90.0).contains(&n.lat) && (-180.0..=180.0).contains(&n.lon), "{n:?}");
    assert!(n.vel.iter().chain(&n.vel_std).chain(&n.pos_std).all(|x| x.is_finite()));
    let Log::GnssVel(g) = last(&v, id::GPS1_VEL) else { panic!() };
    assert!(g.vel.iter().chain(&g.vel_std).all(|x| x.is_finite()) && g.tow_ms < 604_800_000, "{g:?}");
}

fn all_with(chunk: usize) -> (Vec<Frame>, (u64, u64, u64)) {
    let mut f = Framer::new();
    let mut out = Vec::new();
    for c in CAP.chunks(chunk) {
        out.extend(f.push(c));
    }
    (out, (f.crc_errors, f.bad_etx, f.resync_bytes))
}

#[test]
fn chunking_is_irrelevant() {
    let (whole, _) = frames();
    for n in [1, 7] {
        let (v, c) = all_with(n);
        assert_eq!(v, whole, "chunk {n}");
        assert_eq!(c, (0, 0, 0));
    }
}

#[test]
fn garbage_is_resynced_and_counted() {
    let a = encode_frame(0, 44, &[1; 32]);
    let b = encode_frame(0, 1, &[2; 27]);
    let mut bad_crc = encode_frame(0, 6, &[3; 40]);
    bad_crc[10] ^= 0xFF;
    let mut bad_etx = encode_frame(0, 8, &[4; 72]);
    *bad_etx.last_mut().unwrap() = 0;
    let mut s = Vec::new();
    s.extend([0x00, 0xFF, 0x12, 0x34, 0xFF]); // 5 garbage bytes (incl. lone FF)
    s.extend(&a);
    s.extend(&bad_crc);
    s.extend(&bad_etx);
    s.extend([0xFF, 0x5A, 0xFF, 0xFF, 0xFF, 0xFF]); // sync with len 0xFFFF > 4086
    s.extend(&b);
    let run = |n: usize| {
        let mut f = Framer::new();
        let v: Vec<Frame> = s.chunks(n).flat_map(|c| f.push(c)).collect();
        (v, f.crc_errors, f.bad_etx, f.resync_bytes)
    };
    let (v, crc, etx, rs) = run(s.len());
    assert_eq!(v.iter().map(|f| f.id).collect::<Vec<_>>(), [44, 1]);
    assert_eq!((crc, etx), (1, 1));
    assert!(rs > 5 + 1 + 1, "resync {rs}");
    for n in [1, 7] {
        assert_eq!(run(n), (v.clone(), crc, etx, rs), "chunk {n}");
    }
}

#[test]
fn wrap_safe_delta() {
    assert_eq!(us_delta(u32::MAX - 4, 5), 10);
    assert_eq!(us_delta(5, u32::MAX - 4), -10);
    assert_eq!(time_stamp(&[1, 0, 0, 0, 9]), 1);
    assert_eq!(time_stamp(&[1]), 0);
}
