use rig_sensors::{
    bind_udp, get_correction, recv_stamped, Hesai, HesaiCgi, LossCounter, PtcClient, PtpLockTracker, HESAI_PTP_TOLERANCE_NS, RawPacket, Sensor,
    SyncState,
};
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, UdpSocket};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

const PTC_FIXTURE: &[u8] = include_bytes!("data/hesai_correction_ptc.bin");
const CONFIG_JSON: &str = include_str!("data/hesai_lidar_config.json");
const PKT_1262: &[u8] = include_bytes!("../../rig-proto/tests/data/hesai_real_1262.bin");
const PKT_1266: &[u8] = include_bytes!("../../rig-proto/tests/data/hesai_real_1266.bin");
const T: Duration = Duration::from_secs(5);

/// Fake PTC server: reads one request per loop, asserts nothing about the payload, replies `resp`.
fn fake_ptc(resp: Vec<u8>) -> u16 {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    std::thread::spawn(move || {
        for s in l.incoming() {
            let mut s = s.unwrap();
            let resp = resp.clone();
            std::thread::spawn(move || {
                let mut h = [0u8; 8];
                while s.read_exact(&mut h).is_ok() {
                    assert_eq!(h[..2], [0x47, 0x74]);
                    assert_eq!(h[2], 0x05);
                    let n = u32::from_be_bytes([h[4], h[5], h[6], h[7]]) as usize;
                    let mut p = vec![0u8; n];
                    s.read_exact(&mut p).unwrap();
                    s.write_all(&resp).unwrap();
                }
            });
        }
    });
    port
}

/// Fake HTTP server: records request paths, answers with `f(path)`. Returns (base_url, log).
fn fake_http(f: impl Fn(&str) -> String + Send + Sync + 'static) -> (String, Arc<Mutex<Vec<String>>>) {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let base = format!("http://127.0.0.1:{}", l.local_addr().unwrap().port());
    let log = Arc::new(Mutex::new(Vec::new()));
    let (log2, f) = (log.clone(), Arc::new(f));
    std::thread::spawn(move || {
        for s in l.incoming() {
            let (mut s, log, f) = (s.unwrap(), log2.clone(), f.clone());
            std::thread::spawn(move || {
                let mut req = Vec::new();
                let mut b = [0u8; 1];
                while !req.ends_with(b"\r\n\r\n") {
                    if s.read_exact(&mut b).is_err() {
                        return;
                    }
                    req.push(b[0]);
                }
                let req = String::from_utf8_lossy(&req).into_owned();
                let path = req.split_whitespace().nth(1).unwrap().to_string();
                let body = f(&path);
                log.lock().unwrap().push(path);
                let _ = write!(
                    s,
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                    body.len(),
                    body
                );
            });
        }
    });
    (base, log)
}

fn free_udp_port() -> u16 {
    UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port()
}

fn now_ns() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos() as u64
}

fn wait_for(mut cond: impl FnMut() -> bool) {
    let end = std::time::Instant::now() + Duration::from_secs(10);
    while !cond() {
        assert!(std::time::Instant::now() < end, "timed out");
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn ptc_roundtrip() {
    let port = fake_ptc(PTC_FIXTURE.to_vec());
    let mut c = PtcClient::connect(Ipv4Addr::LOCALHOST, port, T).unwrap();
    let corr = get_correction(&mut c).unwrap();
    assert_eq!(corr.elevation_deg[0], 14.999);
    assert_eq!(corr.azimuth_deg[0], -1.042);
}

#[test]
fn ptc_error_code() {
    let port = fake_ptc(vec![0x47, 0x74, 0x05, 3, 0, 0, 0, 0]);
    let mut c = PtcClient::connect(Ipv4Addr::LOCALHOST, port, T).unwrap();
    assert!(get_correction(&mut c).is_err());
}

#[test]
fn cgi_parses_ptp_status() {
    let (base, _) = fake_http(|_| CONFIG_JSON.to_string());
    assert_eq!(HesaiCgi::new(base).ptp_status().unwrap(), ("Tracking".to_string(), Some(2360)));
    let neg = CONFIG_JSON.replace("offset: 2360 ns", "offset: -237250 ns");
    let (base, _) = fake_http(move |_| neg.clone());
    assert_eq!(HesaiCgi::new(base).ptp_status().unwrap(), ("Tracking".to_string(), Some(-237250)));
    let other = CONFIG_JSON.replace("Tracking (offset: 2360 ns)", "Listening");
    let (base, _) = fake_http(move |_| other.clone());
    assert_eq!(HesaiCgi::new(base).ptp_status().unwrap(), ("Listening".to_string(), None));
    // "Locked" seen live; format unverified, so both the bare and the "(offset: N ns)" forms parse.
    for (raw, want) in [("Locked", ("Locked", None)), ("Locked (offset: 1500 ns)", ("Locked", Some(1500)))] {
        let l = CONFIG_JSON.replace("Tracking (offset: 2360 ns)", raw);
        let (base, _) = fake_http(move |_| l.clone());
        assert_eq!(HesaiCgi::new(base).ptp_status().unwrap(), (want.0.to_string(), want.1));
    }
}

#[test]
fn cgi_set_commands() {
    let ok = r#"{"Head":{"ErrorCode":"0","Message":"Success"}}"#;
    let (base, log) = fake_http(move |_| ok.to_string());
    let cgi = HesaiCgi::new(base);
    cgi.set_clock_source_ptp().unwrap();
    cgi.set_sync_angle(true, 0).unwrap();
    cgi.set_udp_sequence(true).unwrap();
    cgi.set_udp_sequence(false).unwrap();
    assert_eq!(
        *log.lock().unwrap(),
        [
            "/pandar.cgi?action=set&object=lidar&key=clock_source&value=1",
            "/pandar.cgi?action=set&object=lidar_sync&key=sync_angle&value=%7B%22sync%22%3A1%2C%22syncAngle%22%3A0%7D",
            "/pandar.cgi?action=set&object=lidar&key=udp_sequence&value=1",
            "/pandar.cgi?action=set&object=lidar&key=udp_sequence&value=0",
        ]
    );
    let (base, _) = fake_http(|_| r#"{"Head":{"ErrorCode":"2","Message":"bad"}}"#.to_string());
    assert!(HesaiCgi::new(base).set_sync_angle(true, 0).is_err());
}

#[test]
fn udp_bind_no_reuse() {
    let (s, actual) = bind_udp(0, 1 << 20).unwrap();
    assert!(actual > 0);
    let port = s.local_addr().unwrap().port();
    assert!(bind_udp(port, 1 << 20).is_err());
}

#[test]
fn recv_stamped_time_close() {
    let (s, _) = bind_udp(0, 1 << 20).unwrap();
    s.set_read_timeout(Some(T)).unwrap();
    let port = s.local_addr().unwrap().port();
    UdpSocket::bind("127.0.0.1:0").unwrap().send_to(b"hello", ("127.0.0.1", port)).unwrap();
    let mut buf = [0u8; 64];
    let (n, ts) = recv_stamped(&s, &mut buf).unwrap();
    assert_eq!(&buf[..n], b"hello");
    assert!(now_ns().abs_diff(ts) < 50_000_000);
}

#[test]
fn recv_stamped_times_out_as_would_block() {
    let (s, _) = bind_udp(0, 1 << 20).unwrap();
    s.set_read_timeout(Some(Duration::from_millis(50))).unwrap();
    let e = recv_stamped(&s, &mut [0u8; 8]).unwrap_err();
    assert!(matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut));
}

#[test]
fn ptp_lock_requires_5s() {
    let s = 1_000_000_000u64;
    let mut t = PtpLockTracker::default();
    for i in 0..5 {
        assert_eq!(t.update(i * s, Some(("Tracking", Some(2360)))), SyncState::Unsynced, "t={i}");
    }
    assert_eq!(t.update(5 * s, Some(("Tracking", Some(-2360)))), SyncState::PtpLocked { offset_ns: Some(-2360) });
    // 47 µs (about the p99 of ptp4l -S) stays locked
    assert_eq!(t.update(6 * s, Some(("Tracking", Some(47_000)))), SyncState::PtpLocked { offset_ns: Some(47_000) });
    // over 1 ms downgrades at once and restarts the 5 s hold
    assert_eq!(t.update(7 * s, Some(("Tracking", Some(1_200_000)))), SyncState::Unsynced);
    assert_eq!(t.update(8 * s, Some(("Tracking", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(12 * s, Some(("Tracking", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(13 * s, Some(("Tracking", Some(100)))), SyncState::PtpLocked { offset_ns: Some(100) });
    // the tolerance itself is inclusive
    assert_eq!(t.update(14 * s, Some(("Tracking", Some(HESAI_PTP_TOLERANCE_NS)))), SyncState::PtpLocked { offset_ns: Some(HESAI_PTP_TOLERANCE_NS) });
    assert_eq!(t.update(15 * s, Some(("Tracking", Some(-HESAI_PTP_TOLERANCE_NS - 1)))), SyncState::Unsynced);
}

#[test]
fn ptp_lock_accepts_locked_state_and_missing_offset() {
    let s = 1_000_000_000u64;
    // "Locked" (any case, with or without an offset part) counts like "Tracking"; the state decides without an offset.
    for (state, offset) in [("Locked", Some(3_000)), ("locked", Some(3_000)), ("LOCKED", None), ("Tracking", None)] {
        let mut t = PtpLockTracker::default();
        assert_eq!(t.update(0, Some((state, offset))), SyncState::Unsynced, "{state}");
        assert_eq!(t.update(4 * s, Some((state, offset))), SyncState::Unsynced, "{state}");
        assert_eq!(t.update(5 * s, Some((state, offset))), SyncState::PtpLocked { offset_ns: offset }, "{state}");
    }
}

#[test]
fn ptp_lock_downgrades_on_other_states_and_unreachable_cgi() {
    let s = 1_000_000_000u64;
    let mut t = PtpLockTracker::default();
    t.update(0, Some(("Tracking", Some(100))));
    assert_eq!(t.update(5 * s, Some(("Tracking", Some(100)))), SyncState::PtpLocked { offset_ns: Some(100) });
    // "Frozen" is what the Hesai reports once the master is gone: unsynced at once, even with a small offset
    assert_eq!(t.update(6 * s, Some(("Frozen", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(7 * s, Some(("Frozen", None))), SyncState::Unsynced);
    assert_eq!(t.update(8 * s, Some(("Listening", None))), SyncState::Unsynced);
    // recovery needs a fresh 5 s
    assert_eq!(t.update(9 * s, Some(("Locked", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(13 * s, Some(("Locked", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(14 * s, Some(("Locked", Some(100)))), SyncState::PtpLocked { offset_ns: Some(100) });
    // unreachable CGI is unknown, not unsynced, and also restarts the hold
    assert_eq!(t.update(15 * s, None), SyncState::Unknown);
    assert_eq!(t.update(16 * s, Some(("Locked", Some(100)))), SyncState::Unsynced);
}

#[test]
fn loss_estimated_from_gaps() {
    let dt = 277_777u64;
    let mut l = LossCounter::default();
    for i in 0..100 {
        l.observe(None, 1_000_000_000 + i * dt);
    }
    assert_eq!(l.lost, 0);
    l.observe(None, 1_000_000_000 + 99 * dt + 5 * dt);
    assert_eq!(l.lost, 4);
    assert!(!l.exact);
}

#[test]
fn loss_exact_with_seq_wrapping() {
    let mut l = LossCounter::default();
    for s in [u32::MAX - 1, u32::MAX, 2] {
        l.observe(Some(s), 0);
    }
    assert_eq!((l.lost, l.exact), (2, true));
}

fn start_hesai(cgi_base: String, ptc_port: u16) -> (Hesai, crossbeam_channel::Receiver<RawPacket>, u16) {
    start_hesai_with(cgi_base, ptc_port, 0)
}

/// `cap` 0 = unbounded channel.
fn start_hesai_with(cgi_base: String, ptc_port: u16, cap: usize) -> (Hesai, crossbeam_channel::Receiver<RawPacket>, u16) {
    let port = free_udp_port();
    let (tx, rx) = if cap == 0 { crossbeam_channel::unbounded() } else { crossbeam_channel::bounded(cap) };
    let mut h = Hesai::new(Ipv4Addr::LOCALHOST, port, ptc_port, cgi_base);
    h.start(tx).unwrap();
    (h, rx, port)
}

fn with_seq(seq: u32) -> Vec<u8> {
    let mut p = PKT_1266.to_vec();
    let n = p.len();
    p[n - 4..].copy_from_slice(&seq.to_le_bytes());
    p
}

#[test]
fn loss_seq_reset_not_counted() {
    let mut l = LossCounter::default();
    for s in [100, 101, 0, 1] {
        l.observe(Some(s), 0);
    }
    assert_eq!(l.lost, 0);
}

#[test]
fn loss_reordered_not_counted() {
    let mut l = LossCounter::default();
    for s in [1, 3, 2, 4] {
        l.observe(Some(s), 0);
    }
    assert_eq!(l.lost, 1);
}

#[test]
fn recv_stamped_detects_truncation() {
    let (s, _) = bind_udp(0, 1 << 20).unwrap();
    s.set_read_timeout(Some(T)).unwrap();
    let port = s.local_addr().unwrap().port();
    UdpSocket::bind("127.0.0.1:0").unwrap().send_to(&[7u8; 3000], ("127.0.0.1", port)).unwrap();
    let e = recv_stamped(&s, &mut [0u8; 2048]).unwrap_err();
    assert_eq!(e.kind(), std::io::ErrorKind::InvalidData);
}

#[test]
fn hesai_oversized_counted_not_forwarded() {
    let (mut h, rx, port) = start_hesai("http://127.0.0.1:1".into(), fake_ptc(PTC_FIXTURE.to_vec()));
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    tx.send_to(&[7u8; 3000], ("127.0.0.1", port)).unwrap();
    tx.send_to(PKT_1262, ("127.0.0.1", port)).unwrap();
    assert_eq!(rx.recv_timeout(T).unwrap().payload.len(), 1262);
    assert!(rx.try_recv().is_err());
    assert_eq!(h.status().malformed, 1);
    h.stop();
}

#[test]
fn start_fails_without_correction() {
    let ptc = fake_ptc(vec![0x47, 0x74, 0x05, 3, 0, 0, 0, 0]);
    let port = free_udp_port();
    let (tx, _rx) = crossbeam_channel::unbounded();
    let mut h = Hesai::new(Ipv4Addr::LOCALHOST, port, ptc, "http://127.0.0.1:1".into());
    let e = h.start(tx).unwrap_err();
    assert!(format!("{e:#}").contains("correction"), "{e:#}");
    // nothing bound: the port is still free
    bind_udp(port, 1 << 20).unwrap();
}

#[test]
fn start_fails_on_unparseable_correction() {
    let junk = b"Laser id,Elevation,Azimuth\n1,abc,0\n";
    let mut resp = vec![0x47, 0x74, 0x05, 0];
    resp.extend((junk.len() as u32).to_be_bytes());
    resp.extend(junk);
    let ptc = fake_ptc(resp);
    let port = free_udp_port();
    let (tx, _rx) = crossbeam_channel::unbounded();
    let mut h = Hesai::new(Ipv4Addr::LOCALHOST, port, ptc, "http://127.0.0.1:1".into());
    let e = h.start(tx).unwrap_err();
    assert!(format!("{e:#}").contains("correction"), "{e:#}");
    bind_udp(port, 1 << 20).unwrap(); // nothing bound
}

#[test]
fn cgi_failure_recorded_not_fatal() {
    let (mut h, _rx, _) = start_hesai("http://127.0.0.1:1".into(), fake_ptc(PTC_FIXTURE.to_vec()));
    let errs = h.meta().settings["meta_errors"].as_array().unwrap().clone();
    assert_eq!(errs.len(), 2, "{errs:?}");
    assert!(errs[0].as_str().unwrap().starts_with("lidar_config"));
    assert!(h.meta().settings["correction_csv"].is_string());
    std::thread::sleep(Duration::from_millis(300)); // first CGI poll has failed by now
    assert_eq!(h.status().last_ptp, None);
    h.stop();
}

#[test]
fn stall_is_accounted_and_stop_clears_connected() {
    let (mut h, rx, port) = start_hesai_with("http://127.0.0.1:1".into(), fake_ptc(PTC_FIXTURE.to_vec()), 1);
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    for _ in 0..3 {
        tx.send_to(PKT_1262, ("127.0.0.1", port)).unwrap();
    }
    // Bounded(1) channel, nobody reading: the 2nd packet blocks the receiver.
    wait_for(|| h.status().stalled_ns > 300_000_000);
    assert!(h.status().connected);
    for _ in 0..3 {
        rx.recv_timeout(T).unwrap();
    }
    assert!(h.status().rcvbuf_actual > 0);
    h.stop();
    assert!(!h.status().connected);
}

#[test]
fn hesai_seq_loss_counts() {
    // CGI unreachable (closed port): sync stays Unknown, data path must still work.
    let (mut h, rx, port) = start_hesai("http://127.0.0.1:1".into(), fake_ptc(PTC_FIXTURE.to_vec()));
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    for seq in [1, 2, 5] {
        tx.send_to(&with_seq(seq), ("127.0.0.1", port)).unwrap();
    }
    for _ in 0..3 {
        rx.recv_timeout(T).unwrap();
    }
    let st = h.status();
    assert_eq!((st.packets, st.lost, st.loss_exact, st.malformed), (3, 2, true, 0));
    h.stop();
}

#[test]
fn hesai_malformed_still_forwarded() {
    let (mut h, rx, port) = start_hesai("http://127.0.0.1:1".into(), fake_ptc(PTC_FIXTURE.to_vec()));
    UdpSocket::bind("127.0.0.1:0").unwrap().send_to(&[1, 2, 3], ("127.0.0.1", port)).unwrap();
    let p = rx.recv_timeout(T).unwrap();
    assert_eq!((p.payload, p.sensor_ts_ns, p.sync, p.kind), (vec![1, 2, 3], 0, 0, 0));
    assert_eq!(h.status().malformed, 1);
    h.stop();
}

#[test]
fn hesai_end_to_end_local() {
    let ptc = fake_ptc(PTC_FIXTURE.to_vec());
    let (base, _) = fake_http(|_| CONFIG_JSON.to_string());
    let (mut h, rx, port) = start_hesai(base, ptc);
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    tx.send_to(PKT_1262, ("127.0.0.1", port)).unwrap();
    tx.send_to(PKT_1266, ("127.0.0.1", port)).unwrap();
    let a = rx.recv_timeout(T).unwrap();
    let b = rx.recv_timeout(T).unwrap();
    assert_eq!((a.kind, a.payload.len(), b.kind, b.payload.len()), (0, 1262, 0, 1266));
    assert!(a.sensor_ts_ns != 0 && b.sensor_ts_ns != 0);
    assert!(now_ns().abs_diff(a.host_rx_ns) < 5_000_000_000);
    wait_for(|| h.status().connected);
    let st = h.status();
    assert_eq!((st.packets, st.malformed), (2, 0));
    assert!(st.last_rx_ns >= a.host_rx_ns);
    // meta carries the CGI config and PTC correction
    let m = h.meta();
    assert_eq!((m.id.as_str(), m.ip.as_str()), ("hesai", "127.0.0.1"));
    assert_eq!(m.streams, ["hesai"]); // the .rpk stream name
    // The CGI poll's raw reading is exposed whatever the lock state (here: tracking, not yet locked).
    wait_for(|| h.status().last_ptp.is_some());
    assert_eq!(h.status().last_ptp, Some(("Tracking".to_string(), Some(2360))));
    assert_eq!(h.status().sync, SyncState::Unsynced);
    assert_eq!(m.settings["lidar_config"]["Body"]["ClockSource"], "1");
    assert!(m.settings["correction_csv"].as_str().unwrap().starts_with("Laser id,"));
    h.stop();
}

#[test]
fn ptp_lock_carried_from_the_previous_rigd() {
    let s = 1_000_000_000u64;
    // a recording that follows a locked preview: the first agreeing status locks at once
    let mut t = PtpLockTracker::carried(true);
    assert_eq!(t.update(0, Some(("Tracking", Some(-1168)))), SyncState::PtpLocked { offset_ns: Some(-1168) });
    // a bad sample drops the carry: from then on the usual 5 s hold
    assert_eq!(t.update(s, Some(("Frozen", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(2 * s, Some(("Tracking", Some(100)))), SyncState::Unsynced);
    assert_eq!(t.update(7 * s, Some(("Tracking", Some(100)))), SyncState::PtpLocked { offset_ns: Some(100) });
    // a carry never overrides a first status that disagrees, or an unreachable CGI
    let mut t = PtpLockTracker::carried(true);
    assert_eq!(t.update(0, Some(("Tracking", Some(5_000_000)))), SyncState::Unsynced);
    assert_eq!(t.update(s, Some(("Tracking", Some(100)))), SyncState::Unsynced);
    let mut t = PtpLockTracker::carried(true);
    assert_eq!(t.update(0, None), SyncState::Unknown);
    assert_eq!(t.update(s, Some(("Tracking", Some(100)))), SyncState::Unsynced);
}
