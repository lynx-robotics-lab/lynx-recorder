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

## 13. Sensor expansion: SBG Ellipse-D and 2× ZED 2i (decided 2026-11-29)

**Inputs from the user:**
- The SBG connects over USB. No PPS is wired; a SparkFun RTK module exists, but its PPS is not connected.
- The ChArUco board is user-defined (squares, sizes, dictionary), with a default and printing on A4 or A3.
- The ZED 2i can't be hardware-triggered. Make timing as tight as software allows.

**Process ownership:**
- A ZED can be opened by only one process. Each camera gets one capture process, `lynx-zed`, which is the only source for preview, calibration and recording.
- `rigd` spawns and supervises these processes, so recording survives a UI crash (§5). It also forwards stop, and merges their status into its status file.
- The SBG is a native Rust driver inside `rigd`, reading serial and parsing sbgECom. Facts come from `docs/spikes/2026-11-29-sbgecom.md` and are checked against a raw capture from the real unit before the parser is trusted.

**ZED SDK:**
- The SDK is proprietary and CUDA-bound, so it can't be baked in. It is an optional runtime dependency.
- `lynx-zed` runs on an interpreter that can `import pyzed`: the system `python3` that the ZED installer set up, found by probing.
- Without it, the Devices tile says "ZED SDK not installed", and every other feature keeps working.

**Recording:**
- **Images:** SVO2 per camera (`zed_<serial>.svo2`, H.265 on NVENC), stored beside the `.rpk` files. Images never go in `.rpk`, because `len` is u16.
- **New `.rpk` kinds:**
  - `4 sbg`: one sbgECom frame per record.
  - `5 zed_imu`: per camera, IMU, magnetometer and barometer samples.
  - `6 zed_frame`: per camera, frame number, SVO index, exposure and image timestamp.
- **Fields:**
  - `sensor_ts_ns` holds the device timestamp: the SBG internal µs clock, or the ZED image or IMU timestamp.
  - `host_rx_ns` holds arrival time, as always.
  - Serial and camera streams have no UDP port, so `StreamDef.port` becomes optional.
- **Stream selection:** the Record screen chooses streams. Unselected sensors are not opened.

**Timing, tightest software sync:**
- **Device clock to host.** Fit with a minimum-delay (lower-envelope) linear fit of `host_rx − device_ts`, which removes USB and scheduler jitter. Both clocks are kept, and raw data is never rewritten.
- **SBG serial latency.** If the SBG appears as an FTDI-style adapter with `latency_timer`, a new helper action sets it to 1 ms: `usb latency <tty>`, validated to be a `ttyUSB*` with a `latency_timer` file.
- **IMU gyro cross-correlation.** Correlating each ZED IMU and the SBG IMU against the Livox IMU (PTP time) gives a per-sensor time offset. It is stored in `session.json` under `time_offsets`, and replay and fusion apply it.
- **Camera settings.** A manual exposure cap (default 8 ms), so the mid-exposure timestamp is tight and ChArUco corners stay sharp. Each camera's grab thread runs at raised priority where permitted.
- **Session metadata.** Every stream records which clock its `sensor_ts` is in, plus the fitted offset and residual.

**ChArUco camera–lidar calibration:**
- **Board.** Defined by squares X×Y, square mm, marker mm and dictionary.
  - Default: the largest board fitting A3 with 5×7 squares and DICT_5X5_100.
  - Printed as a PDF at exact scale on A4 or A3.
  - A "measured square size" field corrects for printer scaling.
- **Camera side.** Factory intrinsics on the rectified left image; it is an extrinsic-only solve. Sub-pixel ChArUco corners go through `solvePnP`, which gives the board pose.
- **Lidar side.**
  - **Accumulation:** while the board is still, both lidars accumulate (Hesai↔Livox is already calibrated), and a static Mid-360 densifies over about 1 s.
  - **Board segmentation:** plane segments whose size and shape match the board.
- **Solve:**
  - Plane-to-plane alignment across varied orientations gives the initial estimate, which is the core of the solve.
  - Refinement then uses lidar points on the board plane and inside the board rectangle.
  - Edges are refinement only: a 40-ring lidar gets few rings on an A3 board.
  - The UI reports how many lidar points and rings hit the board at each pose.
- **Quality report:**
  - plane residual (mm) and reprojection of lidar board points into the image (px);
  - per-pose outliers;
  - a pose-coverage map of tilt, distance and image region;
  - auto-capture when the board has been still for 1 s in both sensors;
  - a live overlay of lidar points on the image.
- **Output.** Saved to `calibration.json` with the frame convention written out: camera frame = ZED left rectified, x right, y down, z forward.

**Diagnostics** (sysfs plus the kernel log through the helper; no root at runtime):
- **ZED:**
  - negotiated speed (5000 = USB 3; 480 flags "USB 2 link");
  - the root hub and controller, and which other devices share it;
  - an estimated bandwidth for the chosen resolution and fps, against a budget per controller;
  - grab errors and frame drops from frame-number and timestamp gaps;
  - USB reset and disconnect events from the kernel log.
- **SBG:**
  - serial link checks: checksum errors, framing errors, missing logs and rate;
  - antenna and cable health: per-antenna satellites and C/N0, dual-antenna heading validity and baseline, and fix type. Any per-antenna open/short status the protocol exposes is shown; anything it doesn't expose is not claimed.
- **Interference test (guided A/B):** SBG C/N0 and satellite count with the cameras streaming versus stopped. USB 3 radiates in the GNSS L1 band, so this answers "is it interfering".

**Record screen:**
- A stream chooser.
- Live quality graphs per stream: rate, drops, latency, sync, satellites and C/N0.
- A 3D orientation marker per IMU:
  - **SBG:** the EKF quaternion.
  - **ZED:** the SDK fused orientation.
  - **Livox:** 6-axis only, so the marker shows accelerometer tilt with yaw drawn as "unreferenced". No fusion filter now.

The existing `replay/imu_strip.py` and theme are reused.

**Stable serial names** (decided 2026-11-29):
- **Problem.** `ttyUSBn` numbers change with plug order, and probing every serial port for the SBG writes to other people's devices.
- **Roles.** A fixed table in the helper and in `system/helper.py`: `sbg`, `vectornav`, `witmotion`, `gnss2`, `imu2` (`[a-z0-9]+`). A role is the symlink `/dev/lynx-<role>`. Adding one means editing both tables.
- **Helper actions.** `serial pin <role> <ttyUSBn|ttyACMn>`, `serial unpin <role>`, `serial list`. Pin reads `idVendor`, `idProduct` and `serial` from sysfs and requires a serial matching `[A-Za-z0-9._-]{1,64}`. An adapter without one is refused: pinning by port path is not supported, because the path changes with the hub port. Two ports with identical ids and serial are refused too.
- **Rules file.** `/etc/udev/rules.d/70-lynx-serial.rules`, one line per role, written atomically (root 0644, flock). A role maps to one device and a device has one role: pinning replaces the old mapping. Only validated text goes into a line: role from the table, ids as four hex digits, serial from the charset above. Then `udevadm control --reload` and `udevadm trigger --subsystem-match=tty --action=add`. The FTDI 1 ms latency rule (`99-lynx-sbg-latency.rules`) stays and applies to any FTDI adapter.
- **Driver.** If `/dev/lynx-sbg` exists, rigd opens only it and never probes another port. If not, it probes only FTDI, CP210x, CH340 and ACM ports, skips any port that another `/dev/lynx-*` symlink points at, and sends nothing to a port until CRC-valid sbgECom frames were seen on it (a port that shows none gets its termios restored). Status carries `pinned` and `stable_path`.
- **App.** The SBG tile shows `/dev/lynx-sbg (pinned to <serial>)` when pinned. When connected but not pinned it shows the hint "Not pinned: pin it so other serial devices are never probed" and a **Pin this device** button (helper `serial pin sbg <tty>`). rigd uses the stable name from its next start.
- **Limit.** A multi-port adapter (FT2232, FT4232) exposes several ttys with one serial, so it cannot be pinned.

**Live viewers** (decided 2026-11-29). The Live tab's main area has three viewers; the sensor, stream, record and quality column stays.
- **Lidar + Cameras:** the point viewport and a camera strip in a splitter. The strip sits right or bottom, and its size is saved. It has one 16:9 tile per camera; double-click a tile to give it the whole strip. **Project lidar** overlays the tap's points, range-coloured, using `cameras.<serial>.T_cam_lidar` (from the Livox frame: the fused Hesai-frame points are first mapped back through the lidar extrinsic). The toggle is greyed until that camera is calibrated.
- **Cameras** (relaid 2026-12-02 after ZED Depth Viewer, for any number of cameras):
  - **Top bar:** ONE (the active camera) or ALL (every enabled camera, one compact row each); the camera chooser (ID; clicking a row in ALL also makes it active); resolution and fps of the active camera, stored and applied like the Devices tile (`store_zed`: the preview restarts; locked while recording); S/N; DEPTH SETTINGS of the active camera.
  - **Left, per camera:** a header (S/N, a DEPTH switch, fps, drops, IMU temperature, link, the depth stats line), a VIEW pane (LEFT, RIGHT, LEFT + RIGHT) and a MEASURE pane (DEPTH in turbo with its range and a hover readout, CONFIDENCE, NORMALS). Stacked in ONE, side by side in ALL; the column scrolls when there are many cameras.
  - **Right:** one GL cloud (≤ 200 k points shared by its cameras) with ZED Depth Viewer's tickboxes: DEPTH SHADING, LIDAR VIEW, IMU ORIENTATION, CONFIDENCE 95 (sets the shown cameras' confidence threshold to 95, unticked 100), VOXEL DOWNSAMPLE (5 cm); per-camera tickboxes in ALL; point size − / +. These options are the viewer's (`zed/cams_ws`), VIEW and MEASURE are per camera (`zed/cam_view`).
  - **Cloud frame:** the active camera's (viewport axes), levelled by its IMU roll and pitch with IMU ORIENTATION (yaw left out: the ZED's is not referenced). Another camera is fused through the calibrations, `T_active_lidar · T_cam_lidar⁻¹`, when both have one; otherwise it is placed 3 m further right, levelled by its own IMU, and the cloud says so. LIDAR VIEW maps the tap's points (Livox frame) through `T_active_lidar` and is greyed without it. Each camera's axes are drawn at its origin.
  - **Extra images:** RIGHT / LEFT + RIGHT (`sl.VIEW.RIGHT` / `SIDE_BY_SIDE` at the preview size, to `/dev/shm/lynx-zed-<serial>-view`) and CONFIDENCE / NORMALS (`sl.VIEW.CONFIDENCE` / `NORMALS` of each depth grab, to `-measure`) are asked for with a second heartbeat flag, `/dev/shm/lynx-zed-<serial>.view` ({view, measure}; absent = LEFT and DEPTH, nothing extra), and never produced while recording. The main preview stays LEFT for the strip, the projection, calibration and auto exposure.
- **Depth is off by default.** It costs nothing until a camera's DEPTH is switched on; the choice is saved per camera (`zed/view_modes`: `image` = off).
  - **Request:** the UI keeps `/dev/shm/lynx-zed-<serial>.depth` fresh, a heartbeat on rigd's 2 Hz status. A flag older than 5 s counts as absent, so a crashed UI stops the GPU work.
  - **Preview:** lynx-zed re-opens the camera with `NEURAL_LIGHT` (about 1.6 s), computes depth only on the grabs it publishes (about 15 Hz), and writes a ≤ 640 px BGR image plus float32 depth in metres to `/dev/shm/lynx-zed-<serial>-depth`. Without the flag it re-opens without depth.
  - **Recording:** lynx-zed never re-opens (that would cut the SVO) and depth stays paused; the cell says so. At HD720@60, depth on cost 4 dropped frames in 34 s while recording, against 0 without.
- **Depth controls** (added 2026-12-02, like ZED Depth Viewer). Each camera has a DEPTH SETTINGS side panel (over the cloud, the active camera's); its settings are saved per serial (`zed/depth` in settings.ini) and only touch the preview depth, never the SVO.
  - **Transport:** the heartbeat flag holds the capture part as JSON (`zed/depth.py`: `capture_params`, written atomically; empty or unreadable means the defaults). lynx-zed clamps everything again and allowlists the mode, so a bad file can't stop the capture.
  - **Re-open (InitParameters):** depth mode, min/max range (m in the UI, the camera's mm in the SDK; 0 = the SDK's limit) and stabilization. The SDK 5.5 RuntimeParameters have no range field. Sliders that re-open apply on release. The status carries the applied settings and the opened mode, and `depth_target` / `depth_switch_ns` while switching, so the cell shows "OPENING CAMERA WITH … DEPTH… n s".
  - **Live (RuntimeParameters):** confidence threshold (100 keeps every pixel; lower drops the uncertain ones), texture confidence threshold, and fill mode, labelled "estimated depth, not measured".
  - **Modes:** all six open on a ZED 2i with SDK 5.5. A NEURAL model that `check_ai_model_status` reports as not optimised for this GPU is optimised in a side thread first (`depth: preparing`, shown even while the previous mode still runs; only depth off is followed meanwhile), while the image keeps running.
  - **Presets:** FAST (NEURAL LIGHT, confidence 95), BALANCED (NEURAL, 95), DENSE (NEURAL PLUS, 100, fill). Confidence 50 left 0.1 to 38 % of the pixels in the NEURAL modes here, so Fast and Balanced keep the SDK's 95. The panel shows the valid % last seen with each.
  - **Stats line:** valid % (pixels with a finite, positive depth over all pixels), median, lynx-zed's depth fps and latency (image time to published), and the process's GPU memory (`nvidia-smi`, every 5 s, off the GUI thread). A warning shows when depth runs below half its target rate (`min(15, fps)`) or the camera below 90 % of its fps, judged from 4 s after a mode opened.
  - **Measure:** clicks on the LEFT image or the measure pane, in normalised coordinates. The depth is the median of the valid 3×3 patch, back-projected through the scaled factory intrinsics. One point gives its depth and XYZ (camera frame); two give the 3D distance.
  - **Snapshots:** `shm.want_snapshot` makes lynx-zed retrieve one full-resolution depth and image on its next depth grab into `/dev/shm/lynx-zed-<serial>-snap`. The UI writes `<recordings>/snapshots/<serial>_<time>.ply` (binary, camera frame, image colours) or `_depth.png` (uint16 mm, 0 = none) plus `_depth.npy` (float32 m), each with a `.json` of K, settings and image time.
- **IMU:** modelled on ZED Sensor Viewer. A list on the left shows the Livox, the SBG and each ZED, greyed when silent. The selected IMU gets a large orientation marker with the Record screen's yaw rules, and accelerometer, gyroscope, magnetometer (ZED), barometer with altitude (ZED) and temperature plots over 10, 30 or 60 s.
  - **Compare** shows every marker side by side with the |ω| traces overlaid.
  - **Estimate time offsets** runs `timesync.gyro_offset` on the last 30 s against the Livox (else the SBG). Device clocks are first mapped to the host with `min_delay_fit` (ZED stamps are host time already). It asks for motion when the gyros barely move.
- **Sample paths** (the 2 Hz status is too slow for plots):
  - **ZED:** lynx-zed writes every IMU sample, with the newest magnetometer, barometer and temperature, to a ring in `/dev/shm/lynx-zed-<serial>-imu` (writer stores the record, then the count; the reader re-checks the count).
  - **SBG:** rigd already taps every sbgECom frame (kind 4). `rigpy.TapReader` decodes IMU_SHORT and EKF_QUAT into `sbg_imu` and `sbg_quat` with device time and `host_rx`. The Livox IMU carries `host_ns` too.

**Out of scope (Plan 4):**
- sensor fusion;
- camera and GNSS replay views (recorded data stays readable; replay shows lidar and IMU as today);
- PPS and GPS as master clock (no PPS wired);
- RTCM forwarding.
