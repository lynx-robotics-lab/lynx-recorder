# Livox control fixtures

Verbatim UDP payloads from `fixtures/raw/golden.pcap`, recorded while livox_ros_driver2 / Livox-SDK2 started
against the Mid-360 at 192.168.1.3 (host 192.168.1.100). `ctrl_matches_sdk_bytes` rebuilds every request with
`ctrl_frame` and asserts byte equality; the fake lidar in `livox_start_handshake_local` replays the acks.

Frame (all little-endian): `AA 00 | len u16 | seq u32 | cmd_id u16 | cmd_type u8 (0 req, 1 ack) | sender u8
(0 host, 1 lidar) | 6 reserved | crc16 u16 (CCITT-FALSE, first 18 bytes) | crc32 u32 (ISO-HDLC over data, 0 if none) | data`.

Discovery (UDP 56000 to the broadcast address; the lidar answers to broadcast too):

| file | frame |
|---|---|
| `disc_req.bin` | 24 B, seq 2, cmd 0x0000, no data |
| `disc_ack.bin` | 48 B, seq 2, cmd 0x0000 ack. Data: ret_code 0, dev_type 9 (Mid-360), sn[16] "47MDN6D003077" + NUL pad, lidar ip 192.168.1.3, cmd_port 56100 |

Control (host 56101 to lidar 56100). Set (cmd 0x0100) data: `key_num u16, reserved u16, (key u16, len u16, value)...`.
Set ack data: `ret_code u8` (0 = ok) + `u16` error key. Host-IP values are `ip[4], host_port u16, lidar_port u16`.

| request | ack | seq | cmd | meaning |
|---|---|---|---|---|
| `req_00` (30 B) | `ack_00` (32 B) | 4 | 0x0101 query | key 0x8010 (fw type); ack = ret 0, 1 key, 0x8010 len 1 value 1 |
| `req_01` (64 B) | `ack_01` | 6 | 0x0100 set | 3 keys in ONE frame: 0x0005 state-info host (192.168.1.100, 56201, 56200), 0x0006 point host (56301, 56300), 0x0007 IMU host (56401, 56400) |
| `req_02` (33 B) | `ack_02` | 7 | 0x0100 set | 0x0000 point data type = 1 (Cartesian, 32-bit) |
| `req_03` (33 B) | `ack_03` | 8 | 0x0100 set | 0x0001 pattern mode = 0 (non-repetitive scan) |
| `req_04` (56 B) | `ack_04` | 9 | 0x0100 set | 0x0012 install attitude = 24 zero bytes |
| `req_05` (33 B) | `ack_05` | 10 | 0x0100 set | 0x001A work mode = 1 (normal) |
| `req_06` (33 B) | `ack_06` | 11 | 0x0100 set | 0x001C IMU enable = 1 |

Every set ack is `ret_code 0`. The SDK sent all requests back to back (about 4 ms in total) and no heartbeat
followed in the capture.
