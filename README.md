# Lynx Recorder

A Linux desktop app for recording raw, time-synced data from a multi-sensor rig, for later SLAM and odometry work.

Current rig: **Hesai Pandar40P**, plus a **Livox Mid-360** with its built-in IMU. The PC serves PTP time to both lidars. GPS + PPS timing, an external IMU and stereo/depth cameras come in later builds.

## Status

| Part | State |
|---|---|
| Rust core (decoders, recording format, native drivers, `rigd` recorder) | Done. Verified against the vendor drivers on a real capture, plus a 30-minute live run with 0 packet loss |
| Python bindings (`rigpy`) + desktop UI (PySide6): Live, Replay, Calibrate, Sync, Devices | Done |
| Installer, PTP helper (the Fix buttons on the Sync tab), packaging (Ubuntu 22.04 / 24.04) | Planned |
| ZED / depth cameras, GPS + PPS, external IMU | Later builds |

## Setup

```bash
scripts/dev-setup.sh      # app/.venv with PySide6 + rigpy, and release builds of rigd and rig-tools
```

Needs Rust (cargo), Python 3.10+ and a C toolchain (for the `rigpy` build).

## Running

```bash
app/.venv/bin/lynx-recorder          # or: app/.venv/bin/python -m lynx_recorder
```

The app starts `rigd` (the recorder, `core/target/release/rigd`) as a detached child, so a recording keeps going if the UI is closed or crashes, and the next launch picks it up again. Settings live in `~/.config/lynx-recorder/`; recordings go to `~/LidarRecordings` unless you change it in the gear menu.

## Screen tour

Every tab in both modes is in [`docs/ui-spec/screens-final/`](docs/ui-spec/screens-final/) (`black_*` and `white_*`; regenerate with `python -m lynx_recorder --shots docs/ui-spec/screens-final`, which replays recorded data and never touches the lidars).

| Tab | What it does | Screenshot |
|---|---|---|
| Live | Live fused point cloud and IMU strip, per-sensor health (rate, packets/s, PTP offset, loss), Record / Stop with a session name | [black](docs/ui-spec/screens-final/black_1_live.png), [white](docs/ui-spec/screens-final/white_1_live.png) |
| Replay | Recording library, 3D viewer (fused / Hesai / Livox), timeline with dropouts and PTP state, stepping and playback, IMU strip | [black](docs/ui-spec/screens-final/black_2_replay.png), [white](docs/ui-spec/screens-final/white_2_replay.png) |
| Calibrate | Livox to Hesai self-calibration from live frames or a replay segment; nothing changes until you accept | [black](docs/ui-spec/screens-final/black_3_calibrate.png), [white](docs/ui-spec/screens-final/white_3_calibrate.png) |
| Sync | PTP master clock, Hesai offset, Livox sync state, frame skew, system checks with the command that fixes each failure | [black](docs/ui-spec/screens-final/black_4_sync.png), [white](docs/ui-spec/screens-final/white_4_sync.png) |
| Devices | One tile per sensor (addresses, ports, firmware and serial when known), IP configuration | [black](docs/ui-spec/screens-final/black_5_devices.png), [white](docs/ui-spec/screens-final/white_5_devices.png) |

## Layout

```
app/         Lynx Recorder desktop app (PySide6) and its tests
core/        Rust workspace
  rig-proto    packet parsing/decoding, frame assembly (no I/O)
  rig-rec      session format: writer, crash-tolerant reader, frame index
  rig-sensors  Hesai (UDP/PTC/CGI) and Livox (native control + data) drivers
  rig-tools    rig-pcap2rec (pcap -> session), rig-dump (session -> .npy)
  rigd         the recorder process
docs/
  design.md            what we're building and why
  recording-format.md  session folder, .rpk/.idx layout, session.json, events
  ui-spec/             approved UI look (run preview2.py), screens-final/ = screenshots of the built app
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

App tests (offscreen, no lidars; they rebuild `rigd` first and replay a pcap through it):

```bash
LYNX_TESTING=1 app/.venv/bin/pytest app/tests
```

`ci/build-in-container.sh ubuntu:24.04` (or `ubuntu:22.04`) runs the same build and tests in a clean container.

The recorder needs the rig network (`192.168.1.100/24` on the lidar NIC) and, for synced timestamps, `ptp4l -i <nic> -S` running on this PC.
