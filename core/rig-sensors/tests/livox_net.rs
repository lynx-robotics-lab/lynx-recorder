use rig_proto::ProtoError;
use rig_sensors::livox::{
    broadcast_addr, ctrl_frame, ctrl_frame_ex, discover_on, discovery_destinations, discover_request, kv_set, parse_ctrl_frame, parse_discovery_ack, setup_requests, Livox,
};
use rig_sensors::{RawPacket, Sensor, SyncState};
use serde_json::{json, Value};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

const POINTS: &[u8] = include_bytes!("../../rig-proto/tests/data/livox_real_points.bin");
const IMU: &[u8] = include_bytes!("../../rig-proto/tests/data/livox_real_imu.bin");
const DISC_REQ: &[u8] = include_bytes!("data/livox_ctrl/disc_req.bin");
const DISC_ACK: &[u8] = include_bytes!("data/livox_ctrl/disc_ack.bin");

macro_rules! fixtures {
    ($kind:literal) => {
        [
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_00.bin")).as_slice(),
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_01.bin")),
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_02.bin")),
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_03.bin")),
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_04.bin")),
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_05.bin")),
            include_bytes!(concat!("data/livox_ctrl/", $kind, "_06.bin")),
        ]
    };
}
const REQS: [&[u8]; 7] = fixtures!("req");
const ACKS: [&[u8]; 7] = fixtures!("ack");

const HOST: Ipv4Addr = Ipv4Addr::new(192, 168, 1, 100);

fn free_udp_port() -> u16 {
    UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port()
}

/// CRC-16/CCITT-FALSE and CRC-32/ISO-HDLC check values, via a frame whose data is "123456789".
#[test]
fn ctrl_crc_vectors() {
    let f = ctrl_frame_ex(0, 0, 0, 0, b"123456789");
    assert_eq!(u32::from_le_bytes(f[20..24].try_into().unwrap()), 0xCBF43926);
    assert_eq!(rig_sensors::livox::crc16(b"123456789"), 0x29B1);
    // No data: crc32 field is 0.
    assert_eq!(&ctrl_frame(1, 0, 0, &[])[20..24], &[0; 4]);
}

#[test]
fn ctrl_matches_sdk_bytes() {
    let reqs = setup_requests(HOST, 56301, 56401);
    assert_eq!(reqs.len(), REQS.len());
    for (i, (r, want)) in reqs.iter().zip(REQS).enumerate() {
        let seq = parse_ctrl_frame(want).unwrap().seq;
        assert_eq!(ctrl_frame(seq, r.cmd_id, 0, &r.data), want, "request {i} ({})", r.name);
    }
    let seq = parse_ctrl_frame(DISC_REQ).unwrap().seq;
    assert_eq!(discover_request(seq), DISC_REQ);
    // kv_set layout: key_num, reserved, (key, len, value)...
    assert_eq!(kv_set(&[(0x1a, vec![1])]), [1, 0, 0, 0, 0x1a, 0, 1, 0, 1]);
}

#[test]
fn ctrl_parse_checks_crcs() {
    for a in ACKS.iter().chain(REQS.iter()) {
        parse_ctrl_frame(a).unwrap();
    }
    let mut bad = REQS[1].to_vec();
    bad[30] ^= 1; // data byte -> crc32
    assert_eq!(parse_ctrl_frame(&bad), Err(ProtoError::BadCrc));
    let mut bad = REQS[1].to_vec();
    bad[5] ^= 1; // header byte -> crc16
    assert_eq!(parse_ctrl_frame(&bad), Err(ProtoError::BadCrc));
    assert!(parse_ctrl_frame(&REQS[1][..40]).is_err());
}

#[test]
fn discovery_reply_parses() {
    let info = parse_discovery_ack(DISC_ACK).unwrap();
    assert!(!info.serial.is_empty());
    assert_eq!(info.ip, Ipv4Addr::new(192, 168, 1, 3));
    assert_eq!(info.cmd_port, 56100);
    assert_eq!(info.dev_type, 9);
    assert!(parse_discovery_ack(DISC_REQ).is_err());
}

#[test]
fn discover_local() {
    let fake = UdpSocket::bind("127.0.0.1:0").unwrap();
    let dest = SocketAddrV4::new(Ipv4Addr::LOCALHOST, fake.local_addr().unwrap().port());
    let t = std::thread::spawn(move || {
        let mut b = [0u8; 64];
        let (n, from) = fake.recv_from(&mut b).unwrap();
        assert_eq!(&b[..n], DISC_REQ);
        fake.send_to(DISC_ACK, from).unwrap();
        fake.send_to(DISC_ACK, from).unwrap(); // duplicate reply is collapsed
    });
    // A destination whose send fails (port 0: EINVAL) must not stop the request reaching the others.
    let found = discover_on(free_udp_port(), &[SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0), dest], Duration::from_millis(400)).unwrap();
    t.join().unwrap();
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].0, Ipv4Addr::LOCALHOST);
    assert_eq!(found[0].1.ip, Ipv4Addr::new(192, 168, 1, 3));
    // Every send failing is an error, not an empty result.
    assert!(discover_on(free_udp_port(), &[SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)], Duration::from_millis(50)).is_err());
}

struct Rig {
    livox: Livox,
    rx: crossbeam_channel::Receiver<RawPacket>,
    point_port: u16,
    imu_port: u16,
    fake: JoinHandle<Vec<Vec<u8>>>,
}

/// Fake lidar: acks each request with the captured ack (seq rewritten, CRCs recomputed), returns the requests.
fn fake_lidar(sock: UdpSocket, n: usize) -> JoinHandle<Vec<Vec<u8>>> {
    sock.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
    std::thread::spawn(move || {
        let mut got = Vec::new();
        let mut buf = [0u8; 2048];
        while got.len() < n {
            let (len, from) = sock.recv_from(&mut buf).unwrap();
            let req = parse_ctrl_frame(&buf[..len]).unwrap();
            let ack = parse_ctrl_frame(ACKS[got.len()]).unwrap();
            assert_eq!((req.cmd_id, req.cmd_type, req.sender_type), (ack.cmd_id, 0, 0));
            sock.send_to(&ctrl_frame_ex(req.seq, ack.cmd_id, 1, 1, &ack.data), from).unwrap();
            got.push(buf[..len].to_vec());
        }
        got
    })
}

fn start_rig() -> Rig {
    let (lidar_port, host_port, point_port, imu_port) = (free_udp_port(), free_udp_port(), free_udp_port(), free_udp_port());
    let lidar_sock = UdpSocket::bind(("127.0.0.1", lidar_port)).unwrap();
    let fake = fake_lidar(lidar_sock, REQS.len());
    let mut livox = Livox::new(Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST, lidar_port, host_port, point_port, imu_port);
    let (tx, rx) = crossbeam_channel::bounded(64);
    livox.start(tx).expect("start");
    Rig { livox, rx, point_port, imu_port, fake }
}

fn send(port: u16, bytes: &[u8]) {
    UdpSocket::bind("127.0.0.1:0").unwrap().send_to(bytes, SocketAddr::from(([127, 0, 0, 1], port))).unwrap();
}

/// The fixtures carry 2026-11-25 sensor timestamps; the sensor now judges sync against the host
/// receive time, so tests re-stamp packets to "now + offset_ns" (offset = sensor - host).
fn restamp(src: &[u8], offset_ns: i64) -> Vec<u8> {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_nanos() as i64;
    let mut p = src.to_vec();
    p[28..36].copy_from_slice(&((now + offset_ns) as u64).to_le_bytes());
    p
}

/// Real point packet with udp_cnt and time_type patched, stamped "now" (clock agrees with the host).
fn pkt(udp_cnt: u16, time_type: u8) -> Vec<u8> {
    pkt_off(udp_cnt, time_type, 0)
}

fn pkt_off(udp_cnt: u16, time_type: u8, offset_ns: i64) -> Vec<u8> {
    let mut p = restamp(POINTS, offset_ns);
    p[7..9].copy_from_slice(&udp_cnt.to_le_bytes());
    p[11] = time_type;
    p
}

fn wait_for(mut cond: impl FnMut() -> bool) {
    let t = Instant::now();
    while !cond() {
        assert!(t.elapsed() < Duration::from_secs(5), "timed out");
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn livox_start_handshake_local() {
    let mut r = start_rig();
    let sent = r.fake.join().unwrap();
    assert_eq!(sent.len(), 7);
    // Point and IMU data ports are announced in the host-IP config frame.
    let cfg = parse_ctrl_frame(&sent[1]).unwrap();
    assert_eq!(cfg.data[0], 3);
    let ports: Vec<u16> = cfg.data[4..].chunks(12).map(|c| u16::from_le_bytes([c[8], c[9]])).collect();
    assert_eq!(ports, [56201, r.point_port, r.imu_port]);

    let (points, imu) = (restamp(POINTS, -1_200_000), restamp(IMU, -1_200_000)); // truly synced: about -1.2 ms
    send(r.point_port, &points);
    send(r.imu_port, &imu);
    let mut got: Vec<RawPacket> = (0..2).map(|_| r.rx.recv_timeout(Duration::from_secs(5)).unwrap()).collect();
    got.sort_by_key(|p| p.kind);
    assert_eq!(got.iter().map(|p| p.kind).collect::<Vec<_>>(), [1, 2]);
    assert_eq!(got[0].payload, points);
    assert_eq!(got[1].payload, imu);
    assert!(got.iter().all(|p| p.sync == 2 && p.sensor_ts_ns > 0));

    let st = r.livox.status();
    assert!(st.connected && st.loss_exact && st.rcvbuf_actual > 0);
    assert_eq!((st.packets, st.malformed, st.lost), (2, 0, 0));
    assert_eq!(st.sync, SyncState::PtpSynced);
    // Per-stream receive times, so an IMU-only outage is visible on its own.
    let (pt, im) = (st.points_last_rx_ns.unwrap(), st.imu_last_rx_ns.unwrap());
    assert_eq!((pt, im), (got[0].host_rx_ns, got[1].host_rx_ns));
    assert_eq!(st.last_rx_ns, pt.max(im));
    let m = r.livox.meta();
    assert_eq!(m.id, "livox");
    assert_eq!(m.streams, ["livox_points", "livox_imu"]); // the .rpk stream names
    let acks = m.settings["acks"].as_array().unwrap();
    assert_eq!(acks.len(), 7);
    assert!(acks.iter().all(|a| a["ret_code"] == 0));
    assert_eq!(m.settings["fw_type"], 1); // carried by the captured query ack
    r.livox.stop();
    assert!(!r.livox.status().connected);
}

#[test]
fn livox_start_fails_without_ack() {
    let ports: Vec<u16> = (0..4).map(|_| free_udp_port()).collect();
    let mut l = Livox::new(Ipv4Addr::LOCALHOST, Ipv4Addr::LOCALHOST, ports[0], ports[1], ports[2], ports[3])
        .with_ack_timeout(Duration::from_millis(100));
    let (tx, _rx) = crossbeam_channel::bounded(1);
    let t = Instant::now();
    let e = l.start(tx).unwrap_err();
    assert!(t.elapsed() < Duration::from_secs(15), "took {:?}", t.elapsed());
    assert!(format!("{e:#}").contains("no ack"), "{e:#}");
    // Sockets are released on failure: the same ports bind again.
    for p in &ports[1..] {
        UdpSocket::bind(("0.0.0.0", *p)).unwrap();
    }
}

#[test]
fn livox_udp_cnt_loss() {
    let r = start_rig();
    for c in [65534u16, 65535, 1] {
        send(r.point_port, &pkt(c, 1));
        r.rx.recv_timeout(Duration::from_secs(5)).unwrap();
    }
    let st = r.livox.status();
    assert_eq!((st.packets, st.lost), (3, 1));
    assert!(st.loss_exact);
}

/// End to end: time_type 1 but the clock disagrees with the host (PTP holdover, drifting) is unsynced
/// per packet and downgrades the reported state at once (beyond 2x tolerance). The debounce rules are
/// unit-tested on `SyncTrack` in `livox/mod.rs`.
#[test]
fn livox_sync_change_logged() {
    let r = start_rig();
    let ev = r.livox.events();
    let mut c = 0u16;
    let mut send_one = |off_ms: f64| {
        c += 1;
        send(r.point_port, &pkt_off(c, 1, (off_ms * 1e6) as i64));
        r.rx.recv_timeout(Duration::from_secs(5)).unwrap().sync
    };
    assert_eq!([send_one(-1.2), send_one(-1.2)], [2, 2]);
    let first: Vec<Value> = ev.try_iter().collect();
    assert_eq!(first.len(), 1, "{first:?}");
    assert_eq!((first[0]["state"].clone(), first[0]["time_type"].clone()), (json!("ptp"), json!(1)));
    assert_eq!(r.livox.status().sync, SyncState::PtpSynced);
    assert_eq!(send_one(-43.0), 1);
    let events: Vec<Value> = ev.try_iter().collect();
    assert_eq!(events.len(), 1, "{events:?}");
    let e = &events[0];
    assert_eq!((e["event"].clone(), e["sensor"].clone(), e["time_type"].clone()), (json!("sync_change"), json!("livox"), json!(1)));
    assert_eq!(e["state"], "unsynced");
    assert!((e["offset_ms"].as_f64().unwrap() + 43.0).abs() < 5.0, "{e}");
    assert!(e["host_rx_ns"].as_u64().unwrap() > 0);
    assert_eq!(r.livox.status().sync, SyncState::Unsynced);
}

/// `offset_ms` is null when the packet has no sensor timestamp.
#[test]
fn livox_sync_change_offset_null_without_timestamp() {
    let r = start_rig();
    let ev = r.livox.events();
    let mut p = pkt(1, 1);
    p[28..36].copy_from_slice(&[0; 8]);
    send(r.point_port, &p);
    assert_eq!(r.rx.recv_timeout(Duration::from_secs(5)).unwrap().sync, 1);
    let e = ev.try_iter().next().unwrap();
    assert_eq!(e["state"], "unsynced");
    assert!(e["offset_ms"].is_null(), "{e}");
}

/// The first packet reports the initial state immediately, with its offset.
#[test]
fn livox_first_packet_event_and_time_type_zero() {
    let r = start_rig();
    let ev = r.livox.events();
    send(r.point_port, &pkt(1, 1));
    assert_eq!(r.rx.recv_timeout(Duration::from_secs(5)).unwrap().sync, 2);
    let e = ev.try_iter().next().unwrap();
    assert_eq!((e["state"].clone(), e["time_type"].clone()), (json!("ptp"), json!(1)));
    assert!(e["offset_ms"].as_f64().unwrap().abs() < 5.0);
    send(r.point_port, &pkt(2, 0)); // time_type 0 is unsynced even with agreeing clocks
    assert_eq!(r.rx.recv_timeout(Duration::from_secs(5)).unwrap().sync, 1);
}

#[test]
fn livox_malformed_counted_and_forwarded() {
    let r = start_rig();
    send(r.point_port, &POINTS[..20]);
    let p = r.rx.recv_timeout(Duration::from_secs(5)).unwrap();
    assert_eq!((p.kind, p.sync, p.sensor_ts_ns, p.payload.len()), (1, 0, 0, 20));
    wait_for(|| r.livox.status().malformed == 1);
    // Oversized datagram: counted, not forwarded.
    send(r.point_port, &[0u8; 4000]);
    wait_for(|| r.livox.status().malformed == 2);
    assert!(r.rx.recv_timeout(Duration::from_millis(300)).is_err());
}

#[test]
fn discovery_broadcast_from_host_ip() {
    let m24 = Ipv4Addr::new(255, 255, 255, 0);
    assert_eq!(broadcast_addr(Ipv4Addr::new(192, 168, 1, 100), m24), Ipv4Addr::new(192, 168, 1, 255));
    assert_eq!(broadcast_addr(Ipv4Addr::new(10, 1, 2, 3), Ipv4Addr::new(255, 255, 0, 0)), Ipv4Addr::new(10, 1, 255, 255));
    assert_eq!(broadcast_addr(Ipv4Addr::new(172, 16, 5, 9), Ipv4Addr::new(255, 255, 255, 252)), Ipv4Addr::new(172, 16, 5, 11));
    // 127.0.0.1 is on lo (/8 on Linux): the netmask is read from the interface.
    let d = discovery_destinations(Ipv4Addr::LOCALHOST, Some(Ipv4Addr::new(192, 168, 1, 3)));
    assert_eq!(d, [SocketAddrV4::new(Ipv4Addr::new(127, 255, 255, 255), 56000), SocketAddrV4::new(Ipv4Addr::new(192, 168, 1, 3), 56000)]);
    // Not a local address: falls back to /24, and no unicast copy without a lidar IP.
    assert_eq!(discovery_destinations(Ipv4Addr::new(10, 255, 255, 1), None), [SocketAddrV4::new(Ipv4Addr::new(10, 255, 255, 255), 56000)]);
}
