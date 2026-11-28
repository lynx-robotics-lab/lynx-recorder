# Lynx Recorder: design

Status: draft for approval, 2026-11-25. Approved UI look: `docs/ui-spec/` (run `preview2.py`; screenshots in `screens/`).

## 1. What and why

A Linux desktop app for collecting raw data from a sensor rig, used later for SLAM and odometry. The current rig is a Hesai Pandar40P and a Livox Mid-360 (with its built-in IMU). It replaces the hand-run ROS scripts (`hesai_livox/start_all.sh`).

The app connects to the sensors, keeps their clocks synced, calibrates them against each other, records raw data to disk, and replays recordings frame by frame.

What matters most: recordings are complete and correctly timestamped, the user never touches a terminal or downloads vendor drivers, and new sensors can be added later without a rewrite.

## 2. Goals, non-goals, anti-goals

**Goals (this build)**
- **Live view:** Hesai, Livox or fused, coloured by sensor, intensity or height, with per-sensor point colours chosen by the user.
- **Record:** raw Hesai packets, Livox point packets and Livox IMU packets, each with sensor time and host receive time, into one folder per session.
- **Replay:** frame by frame; step by fused, Hesai or Livox frame; speeds 0.1×–8×; seek on a timeline with per-sensor lanes, dropout markers and bookmarks.
- **Self-calibration:** Livox → Hesai extrinsic, with current and candidate shown side by side, an explicit Accept/Reject, and kept history. Replay can use the calibration as recorded or the latest one.
- **Sync:** PTP grandmaster on this PC; Hesai PTP plus sync angle 0°; Livox PTP. Live offsets and frame skew, system checks with Fix buttons. The master clock is a setting; "GPS + PPS" appears but is disabled.
- **Colour modes:** Black and White, in the approved ZED-style look with a light violet accent.
- **Platforms:** Ubuntu 22.04 and 24.04, x86_64. A one-command installer. Vendor protocol code built in.

**Non-goals (later builds)**
- GPS + PPS master clock; GPS, external IMU, stereo and depth camera modules.
- ROS bag export and SLAM inside the app.
- Running on machines other than Ubuntu 22.04/24.04 x86_64.

**Anti-goals (failures even if everything else works)**
- Losing or silently corrupting data: a UI crash or freeze must not drop packets, and a crash mid-recording must keep everything written so far.
- A timestamp that looks trustworthy but isn't, for example an unsynced sensor shown as synced.
- Displaying a number the app cannot actually measure.
- Needing the user to download drivers or edit config files.

## 3. Constraints (measured on this rig)

- **Hesai:** 192.168.1.201. UDP 2368 broadcast, 1262-byte packets, 3,600 packets/s at 600 rpm dual return (about 4.5 MB/s). PTC control on TCP 9347, used to read the angle correction from the lidar. Web CGI on port 80 for clock source, PTP status (`PTPStatus: "Tracking (offset: N ns)"`) and sync angle. `Udp_Seq` is 0, so packets carry no sequence number today.
- **Livox:** 192.168.1.3. Points go to host 192.168.1.100:56301 and IMU to :56401 (200 Hz), with control on 56100/56101. Each packet header carries a time-sync flag; no PTP offset value has been seen.
- **Network:** this PC is on `enp5s0`, a Realtek r8169 with no hardware timestamping, so `ptp4l` must use `-S` (software). Rig alias 192.168.1.100/24. The receive buffer must be raised (`rmem_max`).
- **Port ownership:** only one process can receive each sensor port. The app must stop the old ROS pipeline and be the only receiver.
- **Data rate (measured in the 30-minute live soak, 2026-11-25):** about 26 GB/hour of raw data (Hesai 4.6 MB/s, Livox points 2.9 MB/s, Livox IMU 0.02 MB/s). Decoded clouds would be several times larger.
- **Toolkit pitfall:** PySide 6.12 crashes on thousands of repeated `QPainterPath.lineTo` calls. Draw plots with one `drawPolyline` or on the GPU.

## 4. Approaches considered

| | Chosen? | Why |
|---|---|---|
| A. Python UI + C++ recorder | no | Replaced by the Rust core option |
| B. All C++ (Qt) | no | Slowest to build and extend; Qt builds on two distros |
| C. All Python | no | Python pauses can drop packets |
| D. All Rust (egui) | no | Weaker desktop UI, no open3d for calibration |
| **E. Rust core + Python (PySide6 UI and tools)** | **yes, user's pick** | One source of truth for decoding and timing; Qt UI quality; open3d for calibration; two toolchains |
| F. Rust core + C++ Qt GUI + Python tools | no | Three toolchains for no gain over E |

## 5. Architecture

```
 sensors ──UDP/TCP──▶ rigd (Rust recorder process, owns all sensor sockets)
                        │  writes session folders (append-only)
                        │  serves live frames + status over a local socket / shared memory
                        ▼
   lynx_recorder (Python, PySide6 UI) ◀── rigpy (Rust core as a Python module: decode, read, fuse)
        │                                   ▲
        └── calibration, export tools (Python, open3d, numpy) ──┘
   rig-helper (small root helper, polkit-gated): ptp4l control, network alias, rmem_max / wmem_max
```

- **`rigd` runs as a separate process from the UI** (decided). It keeps recording if the UI crashes; PySide aborted the preview process twice. The UI starts it, connects to it, and stops it.
- **Rust workspace crates:**
  - `rig-proto`: Hesai P40 and Livox Mid-360 packet decoders, and the timestamp rules.
  - `rig-sensors`: the `Sensor` trait plus the Hesai and Livox drivers.
  - `rig-rec`: the recording writer and reader.
  - `rig-sync`: clock-source abstraction and PTP status.
  - `rigd`: the recorder binary.
  - `rigpy`: PyO3 bindings, built as an abi3 wheel so one build covers Python 3.10 and 3.12.
- **`Sensor` trait:** id and kind, connect, start/stop, a raw packet stream with `(host_rx_ns, sensor_ts_ns, sync_state, bytes)`, `status()` and `capabilities()`. GPS, IMU and camera modules implement the same trait later.
- **Livox driver (my call):** a native Rust implementation of the published Mid-360 protocol covering discovery, work mode, IMU enable, host IP and parsing; we already parse its point packets by hand. Livox-SDK2 serves only as a test oracle. This avoids C++ build risk on 24.04. Fallback: Livox-SDK2 through FFI, only if the native control path falls short.
- **Hesai driver:** native Rust covering UDP receive, PTC (correction download) and the web CGI (clock source, PTP status, sync angle). The Hesai SDK's pcap mode serves as the decoding oracle.
- **Hesai packet loss (my call):** the app turns on the Hesai "UDP Sequence" option at connect. Packets become 1266 bytes with a sequence number, so loss can be counted exactly. Before that, loss is estimated from timestamp gaps and labelled "estimated".
- **Live data to the UI:** `rigd` assembles frames (Hesai at the sync-angle wrap, Livox in 100 ms PTP-aligned windows) and publishes the latest frame per sensor through shared memory, with JSON status and control over a Unix socket.
- **3D view:** GPU rendering (QOpenGLWidget with point VBOs). **A spike comes first:** prove 164,000 points at 10 Hz plus orbit at 60 fps in PySide6 on both Ubuntu versions before building the screens. Fallback: a Rust wgpu viewport embedded as a native window.

## 6. Recording format (v1, versioned, append-only)

```
~/LidarRecordings/2026-11-25_14-30-02_<name>/
  session.json        format version, app version, sensors + firmware, clock source, sync state at start,
                      spin rate / return mode, notes, start/end time (end written on clean stop)
  hesai.rpk           records: [u64 host_rx_ns][u64 sensor_ts_ns][u8 sync][u8 kind][u16 len][payload]
  livox_points.rpk    same record layout, raw UDP payloads
  livox_imu.rpk       same
  *.idx               frame index (frame no → byte offset, time); rebuilt from .rpk if missing or truncated
  hesai_correction.dat   angle correction read from the lidar at start
  calibration.json    extrinsic in use when recording
  events.jsonl        bookmarks, dropouts, sync changes, PTP offsets sampled at 1 Hz
```

- A crash loses at most the last unflushed chunk (flushed every 0.5 s). The reader tolerates a torn final record.
- Host receive time is always stored, so unsynced recordings and a future GPS clock still have a common reference.

## 7. Screens (per the UI spec)

- **Live:** 3D view, sensor columns with rates and clock state, the recording panel, and the IMU strip.
- **Replay:** recording library, a view with frame number and time, timeline lanes, transport controls, step by sensor, speed, and calibration as recorded or latest.
- **Calibrate:** current vs candidate top-down, the fit score at 10 cm, RMSE and agreement of multiple starts, transform and change, Accept/Reject/Fine-tune, and history.
- **Sync:** big PTP clock, master-clock choice, offsets and frame skew, system checks with Fix, and the offset trace.
- **Devices:** sensor tiles and Add sensor (later builds).

Every number has a real source: Hesai offset from the CGI, Livox shows "synced/unsynced" only, frame skew comes from data, and loss from sequence numbers or is marked estimated.

## 8. Calibration

The existing `hesai_livox/calibrate.py` approach, moved into the app: 1 s of Hesai and 3 s of Livox, cropped to the shared −10°…+18° band, multi-start GICP, scored at 10 cm. Results go to `~/.config/lynx-recorder/calibrations/` with history. Fine-tune offers manual nudge controls.

## 9. Install and privileges

Lynx Recorder installs from a `.deb` per Ubuntu release (`sudo apt install ./lynx-recorder_<version>~<jammy|noble>_amd64.deb`), built by `packaging/build-deb.sh` in a clean container of that release so the venv matches its Python. `install.sh` / `uninstall.sh` stay as a developer fallback that builds from source into the same locations.

The package contains:
- `/opt/lynx-recorder`: the venv (PySide6-Essentials pinned per Python from `app/requirements-py31x.lock`, numpy, scipy, open3d, the `rigpy` wheel, the app) and the `rigd` / `rig-dump` / `rig-pcap2rec` binaries;
- `/usr/bin/lynx-recorder`, the desktop entry and the hicolor icons (SVG plus 16 to 256 px PNGs);
- `/usr/libexec/lynx-recorder/lynx-rig-helper` and a polkit action (`exec.path` = that file) with a rule for the `lynx-recorder` group: a `.pkla` on 22.04 (polkit 0.105), a `.rules` file on 24.04;
- a `lynx-ptp4l@.service` template with software timestamping, **not enabled at boot** (see PTP lifecycle below), and a linuxptp config.

`postinst` creates the group and adds `$SUDO_USER` (apt run through sudo keeps it). It does **not** configure the rig NIC, its IP or the socket buffers: the Sync tab's Fix buttons run `net ensure`, `sysctl rmem`, `sysctl wmem` (the preview tap's send buffer) and `ptp start` through the helper. `/etc/lynx-recorder/rig-nic` is an optional pin: the helper accepts any physical NIC without it. `purge` removes the group and `/etc/lynx-recorder`; user data (`~/.config/lynx-recorder`, recordings) is never touched.

`packaging/test-deb.sh` installs the package in a clean container (dependencies must resolve), runs `lynx-recorder --self-test`, checks `remove` and `purge` leave nothing behind, and runs lintian. Real-lidar testing is the user's.

### PTP lifecycle (decided 2026-11-25)

`ptp4l` runs only while Lynx Recorder needs it, not permanently. On this PC the rig shares its network card with the office LAN (172.19.23.x), so a permanent grandmaster would also announce itself on that network.

- **App opens:** the app starts `ptp4l@<nic>` through `rig-helper`, with no password. The Sync tab and the top bar show "Waiting for PTP lock" until the Hesai is locked and the Livox is synced. That takes about 20–30 s on this rig.
- **Recording before lock:** Record stays available but warns: "Lidars are not synced yet; timestamps will be marked unsynced". Records are honestly flagged, per the sync rules in `docs/recording-format.md`.
- **App closes:** the app stops `ptp4l` unless "Keep PTP running after closing" is on. The lidars drift in holdover, which is harmless while nothing records. `rigd` reports it honestly if a recording ever runs without a master: the Hesai reports "Frozen", and the Livox is marked unsynced once its clock is more than 10 ms off the PC.
- **App crashes:** `ptp4l` is a system service, so it keeps running, and the next launch reuses it. A running `rigd` is never left without a clock because of a UI crash.
- **Setting "Keep PTP running after closing"** (off by default): for using the ROS tools or PandarView with synced timestamps outside the app.
- **Already running:** if `ptp4l` was started some other way (by hand or by another tool), the app uses it, shows "PTP started outside Lynx Recorder", and doesn't stop it on close.
- **Future GPS + PPS master:** the same lifecycle applies to the GPS time chain (`gpsd`/`chrony` plus `ptp4l`).

## 10. Verification

- **Golden fixture:** a few minutes of raw capture (tcpdump on 2368/56301/56401) plus the ROS drivers' decoded clouds and the correction file, captured while both lidars run.
- **Decoder tests:** the Rust Hesai decoder against the Hesai SDK pcap output, point for point; the Livox decoder against the saved driver output.
- **Crash test:** kill `rigd` mid-recording, then check the reader recovers everything up to the last flush.
- **Live soak:** a 30-minute recording at full rate with 0 receive-buffer drops and no gaps over 250 ms.
- **Install test:** `packaging/test-deb.sh` in clean 22.04 and 24.04 containers (install, self-test, remove, purge, lintian).

## 11. Settled details (from the builder check)

- **PTP setup proven on this rig:** `ptp4l -i enp5s0 -S` with linuxptp defaults (IEEE 1588v2, UDPv4, E2E, domain 0). The Hesai reports "Tracking", with offsets settling to within ±1 µs in about 20 s. Livox packets carry `time_type = 1` (PTP), with a lidar-to-host difference of about 1 ms measured at receive. *My calls:* Hesai counts as "locked" when the CGI state is "Tracking" or "Locked" and |offset| <= 1 ms, held for 5 s (revised after the live soak: `ptp4l -S` offsets have p99 47 µs, max 130 µs, and the Hesai also reports "Locked"). Anything else, e.g. "Frozen", is unsynced at once. Livox counts as "synced" only when `time_type = 1` and its clock is within 10 ms of the PC clock. This was revised after a live test showed the Livox keeps `time_type = 1` in PTP holdover while drifting; see `docs/recording-format.md`.
- **Golden fixture:** not captured yet; it needs a lidar-on session. Both Hesai formats will be captured, the current 1262-byte one and 1266-byte with UDP Sequence on, so both have an oracle. The Hesai SDK's pcap source (`source_type: 2`) is already built in `ros2_ws`. Offline development continues from the capture.
- **Writing settings to the lidars (my call):** the app may set Hesai clock source = PTP, sync angle = 0° and UDP Sequence = on, and Livox host IP, work mode and IMU on. It shows what it changed and stores each sensor's settings in `session.json`. The Hesai SDK, and therefore the ROS pipeline, accepts both packet sizes, so the change doesn't break the old setup.
- **Port ownership (my call):** at start, `rigd` checks `/proc/net/udp` for other processes on 2368, 56301 and 56401. It shows them by name and offers "Stop them". It stops only processes owned by the same user, so no root is needed, and never kills anything silently.
- **Calibration source:** live frames from `rigd` by default; a still segment of a recording can be used too. The reference implementation is `/home/mt-labpc/HESAI lidar/hesai_livox/calibrate.py`.
- **Definitions:**
  - *Frame skew:* |Hesai frame start − matched Livox frame start|, using sensor timestamps.
  - *Dropout:* a sensor sends nothing for more than 250 ms.
  - *Hesai loss:* gaps in the sequence numbers.
  - *Livox loss:* gaps in each packet header's `udp_cnt` counter.
  - *A recording is complete* when `session.json` has an end time and per-sensor packet counts.
- **Low disk (my call):** the app warns when less than 30 minutes of recording space is left, and stops cleanly at 2 GB free. It records `"stop_reason": "disk_full"` and alerts the user.
- **Viewer load:** a fused frame is about 164,000 points (144,000 Hesai dual return plus about 20,000 Livox) at 10 Hz. That is the target for the GPU spike.

## 12. Left to the builder

Crate internals, IPC message schema, shared-memory layout, exact UI widget code, and the calibration fine-tune UI details.
