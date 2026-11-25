use rig_proto::{parse_hesai, ProtoError, HESAI_LEN, HESAI_LEN_SEQ};

fn synth_packet(seq: Option<u32>) -> Vec<u8> {
    let mut b = vec![0u8; if seq.is_some() { HESAI_LEN_SEQ } else { HESAI_LEN }];
    for i in 0..10 {
        let o = i * 124;
        b[o..o + 2].copy_from_slice(&[0xFF, 0xEE]);
        b[o + 2..o + 4].copy_from_slice(&(1000 + 20 * i as u16).to_le_bytes());
        for c in 0..40 {
            let p = o + 4 + c * 3;
            b[p..p + 2].copy_from_slice(&(250 + c as u16).to_le_bytes());
            b[p + 2] = c as u8;
        }
    }
    let t = 1240;
    b[t + 8..t + 10].copy_from_slice(&600u16.to_le_bytes());
    b[t + 10..t + 14].copy_from_slice(&123456u32.to_le_bytes());
    b[t + 14] = 0x39;
    b[t + 16..t + 22].copy_from_slice(&[126, 11, 25, 10, 45, 19]);
    if let Some(s) = seq {
        b[1262..1266].copy_from_slice(&s.to_le_bytes());
    }
    b
}

#[test]
fn hesai_parses_fields() {
    let p = parse_hesai(&synth_packet(None)).unwrap();
    assert_eq!(p.blocks[3].azimuth_cdeg, 1060);
    assert_eq!(p.blocks[0].dist_raw[5], 255);
    assert_eq!(p.blocks[9].refl[39], 39);
    assert_eq!(p.motor_rpm, 600);
    assert_eq!(p.return_mode, 0x39);
    assert_eq!(p.seq, None);
}

#[test]
fn hesai_time_is_utc_epoch_ns() {
    let p = parse_hesai(&synth_packet(None)).unwrap();
    assert_eq!(p.sensor_ts_ns, 1_795_603_519_123_456_000);
}

#[test]
fn hesai_parses_seq() {
    let p = parse_hesai(&synth_packet(Some(77))).unwrap();
    assert_eq!(p.seq, Some(77));
}

#[test]
fn hesai_rejects_wrong_length() {
    for n in [1256, 1261, 1300] {
        assert!(matches!(parse_hesai(&vec![0u8; n]), Err(ProtoError::WrongLength(_))));
    }
    let mut b = synth_packet(None);
    b[0] = 0xEE; // old, wrong assumption: block magic is FF EE on the wire
    assert_eq!(parse_hesai(&b).unwrap_err(), ProtoError::BadMagic);
    let mut b = synth_packet(None);
    b[124 + 1] = 0xFF; // any block, second byte
    assert_eq!(parse_hesai(&b).unwrap_err(), ProtoError::BadMagic);
}
