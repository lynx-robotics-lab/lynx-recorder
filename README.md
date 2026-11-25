# Lynx Recorder

A Linux desktop app for recording raw, time-synced data from a multi-sensor rig, for later SLAM and odometry work.

Current rig: **Hesai Pandar40P**, plus a **Livox Mid-360** with its built-in IMU. The PC serves PTP time to both lidars. GPS + PPS timing, an external IMU and stereo/depth cameras come in later builds.

## Status

| Part | State |
|---|---|
| Rust core (decoders, recording format, native drivers, `rigd` recorder) | Done. Verified against the vendor drivers on a real capture, plus a 30-minute live run with 0 packet loss |
| Python bindings + desktop UI (PySide6) | In progress |
| Installer, PTP helper, packaging (Ubuntu 22.04 / 24.04) | Planned |

## Layout

```
core/        Rust workspace
  rig-proto    packet parsing/decoding, frame assembly (no I/O)
  rig-rec      session format: writer, crash-tolerant reader, frame index
  rig-sensors  Hesai (UDP/PTC/CGI) and Livox (native control + data) drivers
  rig-tools    rig-pcap2rec (pcap -> session), rig-dump (session -> .npy)
  rigd         the recorder process
docs/
  design.md            what we're building and why
  recording-format.md  session folder, .rpk/.idx layout, session.json, events
  ui-spec/             approved UI look (run preview2.py), screenshots
  superpowers/plans/   implementation plans
tools/       golden-fixture capture and vendor-oracle comparison scripts
ci/          build-in-container.sh: build + test in clean Ubuntu containers
```

## Build and test

```bash
cd core
cargo test --workspace
cargo build --release -p rigd
./target/release/rigd record --root ~/LidarRecordings --name test --duration 20
```

`ci/build-in-container.sh ubuntu:24.04` (or `ubuntu:22.04`) runs the same build and tests in a clean container.

The recorder needs the rig network (`192.168.1.100/24` on the lidar NIC) and, for synced timestamps, `ptp4l -i <nic> -S` running on this PC.
