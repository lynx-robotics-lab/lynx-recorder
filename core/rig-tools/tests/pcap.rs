use rig_proto::{HESAI_LEN, HESAI_LEN_SEQ};
use rig_rec::SessionReader;
use rig_tools::convert::convert;
use rig_tools::pcap::{for_each_udp, read_pcap, write_pcap, UdpDatagram};
use std::net::Ipv4Addr;

const T0: u64 = 1_795_603_519_000_000_000; // whole microseconds

const P_TS: u64 = T0 + 1000 - 1_200_000;

fn hesai(len: usize) -> Vec<u8> {
    let mut b = vec![0u8; len];
    for i in 0..10 {
        b[i * 124..i * 124 + 2].copy_from_slice(&[0xFF, 0xEE]);
    }
    b[1240 + 16..1240 + 22].copy_from_slice(&[126, 11, 25, 10, 45, 19]);
    b
}

fn livox(time_type: u8, ts: u64) -> Vec<u8> {
    let mut b = vec![0u8; 36 + 24];
    b[11] = time_type; // data_type 0 = IMU, 24 bytes of data
    b[28..36].copy_from_slice(&ts.to_le_bytes());
    b
}

fn dg(i: u64, port: u16, payload: Vec<u8>) -> UdpDatagram {
    UdpDatagram { ts_ns: T0 + i * 1000, src: Ipv4Addr::new(192, 168, 1, 201), src_port: 4000, dst_port: port, payload }
}

#[test]
fn pcap_parses_written_file() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("a.pcap");
    let d = vec![dg(0, 2368, hesai(HESAI_LEN)), dg(1, 56301, livox(1, 5)), dg(2, 9999, vec![1, 2, 3])];
    write_pcap(&p, &d).unwrap();
    let got = read_pcap(&p).unwrap();
    assert_eq!(got.len(), 3);
    for (a, b) in got.iter().zip(&d) {
        assert_eq!((a.ts_ns, a.src, a.src_port, a.dst_port, &a.payload), (b.ts_ns, b.src, b.src_port, b.dst_port, &b.payload));
    }
}

#[test]
fn pcap2rec_makes_session() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("a.pcap");
    let d = vec![
        dg(0, 2368, hesai(HESAI_LEN)),
        dg(1, 56301, livox(1, P_TS)), // clock 1.2 ms behind the capture time: synced
        dg(2, 9999, vec![1, 2, 3]),
        dg(3, 56401, livox(0, 88)),
        dg(4, 2368, vec![0; 10]), // undecodable: kept raw
    ];
    write_pcap(&p, &d).unwrap();
    let out = dir.path().join("out");
    let s = convert(&p, &out, "t").unwrap();
    let r = SessionReader::open(&s.dir).unwrap();
    assert_eq!(r.session().name, "t");
    assert_eq!(r.session().stop_reason.as_deref(), Some("import"));
    assert_eq!(r.session().created_utc, "2026-11-25T10:45:19.000Z");
    assert_eq!(s.packets, [2, 1, 1]);
    assert_eq!(s.malformed, [1, 0, 0]);

    let h: Vec<_> = r.stream("hesai").unwrap().iter().collect();
    assert_eq!(h.len(), 2);
    assert_eq!((h[0].1.host_rx_ns, h[0].1.sync, h[0].1.kind), (T0, 0, 0));
    assert_eq!(h[0].1.sensor_ts_ns, 1_795_603_519_000_000_000); // 2026-11-25 10:45:19 UTC
    assert_eq!((h[1].1.sensor_ts_ns, h[1].1.sync, h[1].2.len()), (0, 0, 10));

    let l: Vec<_> = r.stream("livox_points").unwrap().iter().collect();
    assert_eq!((l[0].1.sensor_ts_ns, l[0].1.sync, l[0].1.kind), (P_TS, 2, 1));
    let i: Vec<_> = r.stream("livox_imu").unwrap().iter().collect();
    assert_eq!((i[0].1.sensor_ts_ns, i[0].1.sync, i[0].1.kind), (88, 1, 2));
}

/// Hand-built classic pcap for the edge cases (magic, linktype, VLAN, IP options, fragments, truncation).
fn eth_udp(vlan: bool, ihl_words: u8, frag: u16, proto: u8, ethertype: u16, port: u16, payload: &[u8]) -> Vec<u8> {
    let mut f = vec![0u8; 12];
    if vlan {
        f.extend([0x81, 0x00, 0x00, 0x05]);
    }
    f.extend(ethertype.to_be_bytes());
    let ihl = ihl_words as usize * 4;
    let mut ip = vec![0u8; ihl];
    ip[0] = 0x40 | ihl_words;
    ip[6..8].copy_from_slice(&frag.to_be_bytes());
    ip[9] = proto;
    ip[12..16].copy_from_slice(&[10, 0, 0, 7]);
    f.extend(ip);
    f.extend(4000u16.to_be_bytes());
    f.extend(port.to_be_bytes());
    f.extend((8 + payload.len() as u16).to_be_bytes());
    f.extend([0, 0]);
    f.extend(payload);
    f
}

fn pcap_bytes(magic: [u8; 4], link: u32, recs: &[(u32, u32, Vec<u8>)]) -> Vec<u8> {
    let mut b = magic.to_vec();
    b.extend([2, 0, 4, 0]);
    b.extend([0u8; 8]);
    b.extend(65535u32.to_le_bytes());
    b.extend(link.to_le_bytes());
    for (s, f, d) in recs {
        b.extend(s.to_le_bytes());
        b.extend(f.to_le_bytes());
        b.extend((d.len() as u32).to_le_bytes());
        b.extend((d.len() as u32).to_le_bytes());
        b.extend(d);
    }
    b
}

#[test]
fn pcap_edge_cases() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("e.pcap");
    let ok = |vlan, ihl| eth_udp(vlan, ihl, 0, 17, 0x0800, 2368, &[9, 9]);
    let recs = vec![
        (1, 500, ok(false, 5)),
        (2, 0, ok(true, 5)),                                  // VLAN
        (3, 0, ok(false, 7)),                                 // IP options
        (4, 0, eth_udp(false, 5, 0x2000, 17, 0x0800, 1, &[])), // MF set
        (5, 0, eth_udp(false, 5, 0x0010, 17, 0x0800, 1, &[])), // fragment offset
        (6, 0, eth_udp(false, 5, 0, 6, 0x0800, 1, &[])),       // TCP
        (7, 0, eth_udp(false, 5, 0, 17, 0x86dd, 1, &[])),      // not IPv4
        (8, 0, vec![0; 20]),                                   // truncated frame
        (9, 0, { let mut f = eth_udp(false, 5, 0, 17, 0x0800, 2368, &[7; 10]); f.truncate(f.len() - 4); f }), // udp_len > captured (snaplen cut)
        (10, 0, { let mut f = eth_udp(false, 5, 0, 17, 0x0800, 2368, &[5, 6]); f.extend([0; 6]); f }), // Ethernet padding
    ];
    // nanosecond magic: fraction is ns
    std::fs::write(&p, pcap_bytes([0x4d, 0x3c, 0xb2, 0xa1], 1, &recs)).unwrap();
    let mut got = Vec::new();
    let st = for_each_udp(&p, |d| got.push(d)).unwrap();
    assert_eq!((st.frames, st.udp, st.skipped), (10, 4, 6));
    assert_eq!(got[0].ts_ns, 1_000_000_500);
    assert_eq!(got.iter().map(|d| d.payload.clone()).collect::<Vec<_>>(), vec![vec![9, 9], vec![9, 9], vec![9, 9], vec![5, 6]]);
    assert_eq!((got[0].src, got[0].src_port, got[0].dst_port), (Ipv4Addr::new(10, 0, 0, 7), 4000, 2368));

    // microsecond magic
    std::fs::write(&p, pcap_bytes([0xd4, 0xc3, 0xb2, 0xa1], 1, &recs[..1])).unwrap();
    assert_eq!(read_pcap(&p).unwrap()[0].ts_ns, 1_000_500_000);

    // linktype other than Ethernet
    std::fs::write(&p, pcap_bytes([0xd4, 0xc3, 0xb2, 0xa1], 113, &recs[..1])).unwrap();
    assert_eq!(read_pcap(&p).unwrap_err().kind(), std::io::ErrorKind::InvalidData);

    // bad magic
    std::fs::write(&p, pcap_bytes([1, 2, 3, 4], 1, &recs[..1])).unwrap();
    assert_eq!(read_pcap(&p).unwrap_err().kind(), std::io::ErrorKind::InvalidData);
}

#[test]
fn pcap_rejects_oversized_record_len() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("o.pcap");
    let good = eth_udp(false, 5, 0, 17, 0x0800, 2368, &[1; 10]);
    let mut b = pcap_bytes([0xd4, 0xc3, 0xb2, 0xa1], 1, &[(1, 0, good.clone())]);
    b.extend([2, 0, 0, 0, 0, 0, 0, 0]);
    b.extend(0x7fff_ffffu32.to_le_bytes());
    b.extend(0x7fff_ffffu32.to_le_bytes());
    b.extend(vec![0u8; 1000]); // far fewer bytes than the claimed length
    std::fs::write(&p, &b).unwrap();
    let mut got = 0;
    let e = for_each_udp(&p, |_| got += 1).unwrap_err();
    assert_eq!(e.kind(), std::io::ErrorKind::InvalidData);
    assert_eq!(got, 1);
}

#[test]
fn truncated_tail_is_clean_end() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("t.pcap");
    let recs = vec![(1, 0, eth_udp(false, 5, 0, 17, 0x0800, 2368, &[1; 100])), (2, 0, eth_udp(false, 5, 0, 17, 0x0800, 2368, &[2; 100]))];
    let full = pcap_bytes([0xd4, 0xc3, 0xb2, 0xa1], 1, &recs);
    for cut in [full.len() - 10, full.len() - (16 + 142) + 7] {
        std::fs::write(&p, &full[..cut]).unwrap();
        let got = read_pcap(&p).unwrap();
        assert_eq!(got.len(), 1, "cut at {cut}");
    }
}

#[test]
fn hesai_seq_variant_is_not_malformed() {
    let dir = tempfile::tempdir().unwrap();
    let p = dir.path().join("a.pcap");
    write_pcap(&p, &[dg(0, 2368, hesai(HESAI_LEN_SEQ))]).unwrap();
    let s = convert(&p, &dir.path().join("o"), "s").unwrap();
    assert_eq!((s.packets[0], s.malformed[0]), (1, 0));
}
