# Golden fixture capture

Captured on 2026-11-25 with both lidars on and the PC as the PTP grandmaster (`ptp4l -i enp5s0 -S`). The Hesai was in PTP tracking, offset about −1.9 µs.

Files go in `fixtures/raw/`, which git ignores because they are large:

| File | Contents |
|---|---|
| `golden.pcap` | 4.8 GB of raw traffic: Hesai 2368 (1262-byte and 1266-byte packets), Livox 56301/56401, Livox control 56000/56100/56101, and PTC 9347 |
| `hesai_correction_ptc.bin` | The raw PTC cmd 0x05 response: an 8-byte header plus 681 bytes of CSV with the header `Laser id,Elevation,Azimuth`. This is the unit's own calibration, not the generic SDK file. |
| `hesai_lidar_config.json`, `hesai_device_info.json` | The CGI `lidar_config` and `device_info` responses |
| `hesai_ros.npz`, `livox_ros.npz` | Output of `dump_ros.py`, 90 s, from the vendor ROS drivers (`hesai_livox/start_all.sh`) |
| `seq/hesai_ros.npz`, `seq/livox_ros.npz` | 20 s with Hesai UDP Sequence on (1266-byte packets), driver restarted after enabling |

## Procedure

1. Start the capture, which records alongside the drivers without taking their ports:
   ```
   sudo tcpdump -i enp5s0 -w ~/rig_golden.pcap 'udp port 2368 or udp port 56301 or udp port 56401 or udp port 56000 or udp port 56100 or udp port 56101 or tcp port 9347'
   ```
2. Save the PTC 0x05 response and the CGI JSON, before starting the drivers.
3. Run `hesai_livox/start_all.sh`, stop rviz2, then run `tools/fixture/dump_ros.py fixtures/raw 90`.
4. Record with sequence numbers on: set `udp_sequence=1`, **restart the Hesai driver**, run `dump_ros.py fixtures/raw/seq 20`, then set `udp_sequence=0`.
5. Stop tcpdump and move the pcap to `fixtures/raw/golden.pcap`.

## Lesson learned

The Hesai SDK fixes its packet size from the first packet it sees. Toggling UDP Sequence mid-run makes it reject every packet ("point cloud size is should be 1262, but is 1266"). So the 1266-byte reference must come from a driver started with the sequence setting already on. In the main 90 s dump, Hesai frames are missing for the 35 s window when sequence numbers were toggled on mid-run (550 frames instead of about 900).
