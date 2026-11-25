use chrono::{TimeZone, Utc};
use rig_rec::{RecHeader, SessionWriter, StreamWriter, MAGIC};
use std::time::{Duration, Instant};

fn t0() -> chrono::DateTime<Utc> {
    Utc.with_ymd_and_hms(2026, 11, 25, 14, 30, 2).unwrap()
}

#[test]
fn writer_layout() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("a.rpk");
    let mut w = StreamWriter::create(&p).unwrap();
    let h1 = RecHeader { host_rx_ns: 0x0102030405060708, sensor_ts_ns: 0x1112131415161718, sync: 2, kind: 1, len: 3 };
    let h2 = RecHeader { host_rx_ns: 9, sensor_ts_ns: 10, sync: 0, kind: 2, len: 2 };
    assert_eq!(w.append(h1, &[0xAA, 0xBB, 0xCC]).unwrap(), 8);
    assert_eq!(w.append(h2, &[1, 2]).unwrap(), 8 + 20 + 3);
    w.flush_sync().unwrap();
    assert_eq!((w.packets(), w.bytes()), (2, 8 + 23 + 22));
    let b = std::fs::read(&p).unwrap();
    assert_eq!(&b[..8], MAGIC);
    let mut exp = Vec::new();
    exp.extend(0x0102030405060708u64.to_le_bytes());
    exp.extend(0x1112131415161718u64.to_le_bytes());
    exp.extend([2u8, 1]);
    exp.extend(3u16.to_le_bytes());
    assert_eq!(&b[8..28], &exp[..]);
    assert_eq!(&b[28..31], &[0xAA, 0xBB, 0xCC]);
    assert_eq!(b.len(), 8 + 23 + 22);
}

#[test]
fn oversize_payload_rejected() {
    let dir = tempfile::tempdir().unwrap();
    let mut w = StreamWriter::create(&dir.path().join("a.rpk")).unwrap();
    let h = RecHeader { host_rx_ns: 0, sensor_ts_ns: 0, sync: 0, kind: 0, len: 0 };
    let e = w.append(h, &vec![0u8; 65536]).unwrap_err();
    assert_eq!(e.kind(), std::io::ErrorKind::InvalidInput);
    assert_eq!(w.packets(), 0);
}

#[test]
fn session_folder_name() {
    let dir = tempfile::tempdir().unwrap();
    let w = SessionWriter::create(dir.path(), "test", t0()).unwrap();
    let out = w.finish("user", t0()).unwrap();
    assert_eq!(out.file_name().unwrap(), "2026-11-25_14-30-02_test");
    // never overwrite an existing session
    let e = SessionWriter::create(dir.path(), "test", t0()).err().unwrap();
    assert_eq!(e.kind(), std::io::ErrorKind::AlreadyExists);
}

#[test]
fn session_json_open_then_finished() {
    let dir = tempfile::tempdir().unwrap();
    let mut w = SessionWriter::create(dir.path(), "test", t0()).unwrap();
    let folder = dir.path().join("2026-11-25_14-30-02_test");
    let read = || -> serde_json::Value {
        serde_json::from_slice(&std::fs::read(folder.join("session.json")).unwrap()).unwrap()
    };
    let j = read();
    assert!(j["ended_utc"].is_null() && j["stop_reason"].is_null());
    assert_eq!(j["format"], 1);
    assert_eq!(j["clock_source"], "pc_ptp");
    let h = RecHeader { host_rx_ns: 1, sensor_ts_ns: 2, sync: 2, kind: 0, len: 0 };
    let s = w.stream("hesai", 0).unwrap();
    s.append(h, &[1]).unwrap();
    s.append(h, &[2]).unwrap();
    w.event(serde_json::json!({"e": "start"})).unwrap();
    w.write_file("extra/cal.json", b"{}").unwrap();
    let out = w.finish("user", t0()).unwrap();
    assert_eq!(out, folder);
    let j = read();
    assert_eq!(j["stop_reason"], "user");
    assert!(j["ended_utc"].is_string());
    assert_eq!(j["streams"]["hesai"]["packets"], 2);
    assert_eq!(j["streams"]["hesai"]["file"], "hesai.rpk");
    assert_eq!(j["streams"]["hesai"]["bytes"], 8 + 2 * 21);
    assert!(!folder.join("session.json.tmp").exists());
    assert_eq!(std::fs::read_to_string(folder.join("events.jsonl")).unwrap(), "{\"e\":\"start\"}\n");
    assert_eq!(std::fs::read(folder.join("extra/cal.json")).unwrap(), b"{}");
}

#[test]
fn tick_flushes_every_500ms() {
    let dir = tempfile::tempdir().unwrap();
    let mut w = SessionWriter::create(dir.path(), "test", t0()).unwrap();
    let folder = dir.path().join("2026-11-25_14-30-02_test");
    let h = RecHeader { host_rx_ns: 1, sensor_ts_ns: 2, sync: 1, kind: 1, len: 0 };
    w.stream("livox", 1).unwrap().append(h, &[7; 10]).unwrap();
    w.event(serde_json::json!({"x": 1})).unwrap();
    let now = Instant::now();
    let size = || std::fs::metadata(folder.join("livox.rpk")).unwrap().len();
    assert_eq!(size(), 8); // MAGIC is durable at create; the record is still buffered
    w.tick(now + Duration::from_millis(600)).unwrap();
    assert_eq!(size(), 8 + 30);
    assert!(std::fs::metadata(folder.join("events.jsonl")).unwrap().len() > 0);
}
