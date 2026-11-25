use rig_proto::{FrameMark, HesaiBlock, HesaiFramer, HesaiPacket, LivoxFramer};

fn pkt(az: u16, ts: u64) -> HesaiPacket {
    let blk = HesaiBlock { azimuth_cdeg: az, dist_raw: [0; 40], refl: [0; 40] };
    HesaiPacket {
        blocks: std::array::from_fn(|_| blk.clone()),
        motor_rpm: 600,
        return_mode: 0x37,
        sensor_ts_ns: ts,
        seq: None,
    }
}

#[test]
fn hesai_frame_on_wrap() {
    let mut f = HesaiFramer::new(0);
    assert_eq!(f.push(&pkt(35000, 1)), None);
    assert_eq!(f.frame_no(), 0);
    assert_eq!(f.push(&pkt(35800, 2)), None);
    assert_eq!(f.push(&pkt(200, 3)), Some(FrameMark { frame_no: 1, start_ns: 3 }));
    assert_eq!(f.frame_no(), 1);
    assert_eq!(f.push(&pkt(1000, 4)), None);
}

#[test]
fn hesai_frame_on_split_9000() {
    let mut f = HesaiFramer::new(9000);
    assert_eq!(f.push(&pkt(8000, 1)), None);
    // crosses 9000 directly
    assert_eq!(f.push(&pkt(9100, 2)), Some(FrameMark { frame_no: 1, start_ns: 2 }));
    assert_eq!(f.push(&pkt(35000, 3)), None);
    // wrap lands before split: no new frame
    assert_eq!(f.push(&pkt(500, 4)), None);
    assert_eq!(f.push(&pkt(9500, 5)), Some(FrameMark { frame_no: 2, start_ns: 5 }));
    // wrap that jumps past split
    assert_eq!(f.push(&pkt(35000, 6)), None);
    assert_eq!(f.push(&pkt(9200, 7)), Some(FrameMark { frame_no: 3, start_ns: 7 }));
}

const MS: u64 = 1_000_000;
const T: u64 = 1_700_000_000_000_000_000; // multiple of 100 ms

#[test]
fn livox_frame_on_100ms_boundary() {
    let mut f = LivoxFramer::new(100 * MS);
    assert_eq!(f.push(T + 50 * MS), None);
    assert_eq!(f.push(T + 99 * MS), None);
    assert_eq!(f.push(T + 100 * MS), Some(FrameMark { frame_no: 1, start_ns: T + 100 * MS }));
    assert_eq!(f.push(T + 150 * MS), None);
}

#[test]
fn livox_time_backwards_new_frame() {
    let mut f = LivoxFramer::new(100 * MS);
    assert_eq!(f.push(T + 250 * MS), None);
    assert_eq!(f.push(T + 50 * MS), Some(FrameMark { frame_no: 1, start_ns: T }));
}

#[test]
fn livox_zero_period_no_panic() {
    let mut f = LivoxFramer::new(0);
    assert_eq!(f.push(5), None);
    assert!(f.push(9).is_some());
}
