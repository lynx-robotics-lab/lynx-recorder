# Changelog

All notable changes to Lynx Recorder. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versions follow
[Semantic Versioning](https://semver.org/). The version lives in `app/lynx_recorder/__init__.py` and every crate and
package file; `app/tests/test_version.py` keeps them equal. Release steps: add an entry here, bump the version, tag
`vX.Y.Z`, build the debs (`packaging/build-deb.sh ubuntu:22.04` and `ubuntu:24.04`), publish a GitHub Release with them,
then `packaging/publish-apt.sh X.Y.Z` to point the apt repository at it. Attach the rigpy wheel
(`packaging/build-rigpy-wheel.sh`) to the release too: Lynx Forge installs it.

## [Unreleased]

## [0.4.8] - 2026-12-05

For Lynx Forge, the new processing app: it reads recordings through rigpy.

### Added
- `rigpy.Session.read_sbg(t0_ns, t1_ns)` reads a recorded SBG stream: IMU, quaternion, the INS solution (EKF_NAV) and
  the GNSS fix (GPS1_POS, with fix type and satellites).
- `packaging/build-rigpy-wheel.sh` builds the rigpy wheel for Lynx Forge; releases attach it next to the debs.

## [0.4.7] - 2026-12-05

### Fixed
- **A recording in sync the whole time showed PARTIAL SYNC in Replay.** The unplugged SBG was part of the recording
  (0 packets, ending "unsynced") and the badge counted it. A sensor that recorded nothing no longer counts, so
  recordings made before this release read **PTP** again.
- A selected SBG that is not plugged in (its Streams box greyed out) is left out of the recording, so what the boxes
  show is what gets recorded. The preview still looks for it, and plugging it in brings its box back.

## [0.4.6] - 2026-12-05

### Fixed
- **The first seconds of every recording were marked unsynced.** Record starts a new recorder process, which held the
  Hesai unsynced for 5 s even when the preview had it locked the whole time. The lock the preview saw is now carried
  over and confirmed by the first PTP status (on the rig: locked 50 ms after the start, was 5.2 s). A first status that
  disagrees still counts as unsynced at once.

### Changed
- **While recording, the lidar view and the camera images are off**, so the recording gets the CPU. Each view has its
  own **Show** button, and **HIDE VIEW** turns it off again; the rates, sync and timer keep running. Everything comes
  back on when the recording stops.
- `packaging/dev-push.sh`: extra ssh options in `SSHOPT`, and the dev copy's ZED capture finds `rigpy` (a dev-copy
  recording had lost its ZED data).

## [0.4.5] - 2026-12-05

ZED points in the fused lidar view, and a UI pass for reading the rig's state at a glance on a laptop.

### Added
- **ZED POINTS IN 3D** (Live → LIDAR + CAMERAS, camera strip header): the calibrated cameras' depth points join the
  fused lidar view in their image colours, through the accepted camera ↔ lidar calibration. Ticking it turns DEPTH on.
- ZED latency on the camera tile (`63 MS LATENCY`), in the Cameras viewer header and in the depth line.
- A readiness badge in the header: green when PTP is locked and the rig is ready to record, amber when not synced,
  red while recording or when something failed.
- Keyboard shortcuts: Ctrl+R records / stops from any tab, Ctrl+1…5 switch tabs.
- `packaging/dev-push.sh USER@HOST [--rigd]` runs this checkout's code over an installed deb on a test machine
  ("Lynx Recorder (dev)"), without a build.

### Changed
- Status has its own colours (green / amber / red); the violet accent now only marks selection.
- The Record button says what a click records: filled red **Record**, amber **Record (unsynced)** when the lidars are
  not synced, **Stop recording** while recording. It stays pinned at the bottom of the Live column.
- The Sync tab leads with the PTP state, in its colour; the clock sits under it.
- Recorder and calibration failures say what went wrong and what to do next (with an "Open the log" link), instead of
  `RIGD FAILED (EXIT 1)` or `ValueError: …`.
- Calibration instructions are numbered steps; hints and messages are sentence-case text instead of small capitals;
  secondary text has more contrast in both themes.
- The window fits a 1366×768 laptop: Replay moves its calibration choice to a second row when narrow, and the
  Calibrate and Sync side columns scroll.
- SCENE (DEPTH) uses ZED depth out to 3.5 m (was 6 m): NEURAL PLUS depth on a wall at 4.7 m was biased enough to pull
  the fit 15 cm along the view axis.

### Fixed
- The camera pickers in Live → Cameras were blank white boxes in the Black theme.
- The SBG button read "Apply _save to device".
- Disabled stream boxes (SBG, ZED) looked ticked.

## [0.4.4] - 2026-12-03

### Changed
- **SCENE (DEPTH) accepts fits up to 30 cm and 15° from the measured layout** (was 10 cm and 10°): on the rig a fit
  with 288,600 matching lidar points landed 17 cm and 4° away, so the layout numbers, not the fit, were off. Beyond
  10 cm or 5° the result says so, with the offset right / down / forward; the overlay and the board check decide.
- Each captured view is saved to `~/.cache/lynx-recorder/scene/` (the newest 10) for a later look.
- The SCENE (DEPTH) image is the camera's full resolution (it showed the downscaled preview); the lidar overlay is
  drawn off the GUI thread.

### Fixed
- An upgrade no longer says "log out and in again": only the first install adds the group and asks for it.

## [0.4.3] - 2026-12-03

SCENE (DEPTH) calibration fixes from the first run on the rig.

### Fixed
- **"No fit within 10 cm or 10°" with the rig on the floor.** The score left out the biggest plane in the ZED depth as
  "the floor", but a ZED 2 cm above the floor hardly sees it, so that plane was the lander's front face. The floor is now
  the lidar's lowest level plane, which is never a wall or the lander.
- The heading is searched in 1° steps before refining (was 15° starts), and the fit is softly held to the measured
  layout (5 cm, 1.5° of tilt; the heading is free), so a direction the scene does not pin down stays put instead of
  drifting past the limit. ZED depth is used out to 6 m (was 4.5 m).
- The error now says how far the best fit was from the layout and how many lidar points matched.

## [0.4.2] - 2026-12-03

Camera–lidar calibration without a board, and lidar sync on Ubuntu 24.04.

### Added
- **SCENE (DEPTH) calibration mode** (Calibrate screen): the camera ↔ lidar extrinsic from a still scene, no board
  needed. Each view is three full-resolution ZED depth snapshots (median-combined, depth edges dropped) and 3 s of
  Livox + Hesai points; point-to-plane ICP runs from 24 headings around the rig's measured layout, rejects any fit more
  than 10 cm or 10° from it, and ranks the rest by lidar points whose depth matches the ZED's at the same pixel, floor
  left out. Several views (the scene moved in between) are solved together. A ChArUco board in view is a check only:
  lidar distance from its plane and the ZED depth scale on it. It also reports which way the Livox x axis and the
  Hesai 0° point. Saved to the same `calibration.json` camera entry as the board method (`method: scene_depth`).

### Fixed
- **Lidars sync on Ubuntu 24.04.** linuxptp 4.x sends PTP 2.1, which the Hesai and Livox ignore; the 24.04 package and
  `install.sh` now set `ptp_minor_version 0` (linuxptp 3.x on 22.04 does not know the option and needs nothing).
- **No false "Receive buffer" warning with the Livox.** It reported its 4 MB IMU socket's buffer instead of the 16 MB
  point socket's.

## [0.4.1] - 2026-12-02

Camera–lidar calibration fixes.

### Fixed
- **The still-board timer now starts on a still board.** The limits (0.2°, 2 mm) were below the pose jitter of an A4
  board (about 1° and 2 mm frame to frame), and one missed detection restarted it. They are now 2° and 1 cm, a gap under
  0.5 s no longer restarts it, and each captured pose is the average over its still second.
- **Hesai points show in the lidar overlay** when "Add Hesai points" is ticked (it drew only Livox points). Until a
  transform exists, the image says the overlay appears after 3 tilted poses.

## [0.4.0] - 2026-12-02

ZED Depth Viewer–style Cameras viewer for any number of cameras.

### Changed
- **Cameras viewer laid out like ZED Depth Viewer, for any number of cameras:**
  - top bar: ONE / ALL, the camera chooser (ID), resolution and fps of the chosen camera (restarts the preview; locked
    while recording), its S/N and DEPTH SETTINGS;
  - per camera: a DEPTH switch (off by default), a VIEW pane (LEFT, RIGHT, LEFT + RIGHT) and a MEASURE pane (DEPTH,
    CONFIDENCE, NORMALS), stacked for one camera and side by side in a row each for ALL;
  - one point cloud for all shown cameras with DEPTH SHADING, LIDAR VIEW, IMU ORIENTATION, CONFIDENCE 95 and VOXEL
    DOWNSAMPLE tickboxes, a tickbox per camera, point size − / + and each camera's axes. Cameras calibrated to the lidar
    are fused into one cloud; the others are placed beside it, and the cloud says so.
- The point cloud's colour, point size and density left the DEPTH SETTINGS panel for the tickboxes on the cloud.

## [0.3.0] - 2026-12-02

ZED Depth Viewer–style depth controls per camera.

### Added
- **Depth settings per camera** in the Live tab's Cameras viewer (a DEPTH SETTINGS side panel in each cell, like ZED
  Depth Viewer), saved per serial; depth stays off by default and paused while recording:
  - depth mode: PERFORMANCE, QUALITY, ULTRA, NEURAL LIGHT, NEURAL, NEURAL PLUS (all open on a ZED 2i with SDK 5.5); a
    change re-opens the camera and the cell shows the switch; a NEURAL model not yet optimised for the GPU is prepared
    first ("PREPARING … MODEL") while the image keeps running;
  - confidence and texture confidence thresholds and "Fill holes (estimated depth, not measured)", applied live;
  - depth range min / max and depth stabilization (re-open);
  - presets FAST (NEURAL LIGHT), BALANCED (NEURAL), DENSE (NEURAL PLUS, confidence 100, fill) with the valid depth last
    seen with each, and RESET TO DEFAULTS;
  - colour range (auto or fixed), point cloud colour (image, depth, height), point size and density (full, 1/2, 1/4);
  - live stats: valid depth %, median depth, depth fps and latency, the capture process's GPU memory; a warning when
    depth is too heavy for the PC;
  - measure tool: click a point for its depth and XYZ, two for the 3D distance;
  - snapshots at full resolution to `snapshots/` in the recordings folder: point cloud (.ply) or depth (16-bit .png in
    mm + float32 .npy in m), each with a .json of the intrinsics and settings.

## [0.2.0] - 2026-11-29

New sensors: SBG Ellipse-D dual-antenna GNSS/INS and Stereolabs ZED 2i cameras, plus camera–lidar calibration and new
Live viewers. Plan: `docs/superpowers/plans/2026-11-29-sensors.md`; design: `docs/design.md` §13.

### Added
- **SBG Ellipse-D** native driver in rigd (sbgECom over USB serial). It does the following:
  - auto-detects the port and baud rate, and records every frame to `sbg.rpk`;
  - reports health in plain words: fix type, satellites per antenna, dual-antenna heading and baseline, C/N0,
    interference and spoofing, serial link errors;
  - adds a Devices tile.
- **SBG "Apply & save to device"**: IMU at 200 Hz and EKF quaternion at 50 Hz, saved to the unit's flash, with an
  explicit confirmation.
- **ZED 2i capture process** (`lynx-zed`, one per camera, supervised by rigd):
  - resolution and fps chosen from the supported modes;
  - SVO2 recording (H.265) plus `zed_<serial>_imu` and `zed_<serial>_frame` streams;
  - an exposure cap for sharp, tightly timed frames;
  - shared-memory preview and the IMU sample ring;
  - real-time priority limits for the `lynx-recorder` group.
- **ZED depth preview**, on demand and off by default, paused while recording.
- **Live viewers**, as tabs:
  - **LIDAR + CAMERAS:** resizable camera strip, lidar projection once calibrated.
  - **CAMERAS:** grid for any number of cameras, each with IMAGE / DEPTH / POINT CLOUD / SIDE BY SIDE.
  - **IMU:** ZED Sensor Viewer–style orientation and accelerometer, gyro, magnetometer, barometer and temperature plots,
    with COMPARE and gyro time-offset estimation.
- **Record screen:**
  - stream chooser;
  - live data-quality sparklines;
  - a 3D orientation marker per IMU, with yaw always shown with its source and accuracy.
- **ChArUco calibration:**
  - board generator (user-defined squares, sizes and dictionary; default per paper; exact-scale A4/A3 PDF with a check
    bar);
  - camera–lidar calibration (still-board auto-capture, coverage map, plane-based solver with refinement, quality
    report, lidar-on-image overlay).
- **Timing tools:** minimum-delay device-clock fit and gyro cross-correlation time offsets (`timesync.py`).
- **USB diagnostics:**
  - link speed, controller sharing, ZED bandwidth budget;
  - one ZED 2i counted as one camera;
  - serial latency check, a 1 ms latency udev rule, and a helper action.
- **Stable serial names:** `/dev/lynx-<role>` (sbg, vectornav, witmotion, gnss2, imu2), pinned by the adapter's USB
  serial. A pinned SBG means rigd never probes other serial ports.
- **Recording format:** record kinds 4 (`sbg`), 5 (`zed_imu`) and 6 (`zed_frame`); the UDP port is optional per stream.
- `rigpy.StreamWriter` / `read_records` and SBG samples from the live tap.

### Changed
- The header's two colour-mode buttons are now one sun/moon toggle switch.

### Fixed
- **A switched-off lidar no longer stops rigd:** it is skipped and reported (`skipped_sensors`), and the other sensors
  run. A Hesai that is off is detected in about 1.5 s, down from about 20 s.
- **Polkit:**
  - no password for `lynx-recorder` members on Ubuntu 22.04, where GNOME apps run outside the logind session;
  - the app no longer re-prompts in the background;
  - Sync explains that a reboot is needed when user lingering is on.
- The camera–lidar overlay no longer crashes when no lidar point falls inside the image.

## [0.1.0] - 2026-11-28

First release: recorder and app for a Hesai Pandar40P plus Livox Mid-360 rig on Ubuntu 22.04 and 24.04.

### Added
- **Rust core:**
  - Hesai P40 and Livox Mid-360 decoders, checked against the vendor drivers on a real capture;
  - native Hesai (UDP, PTC, CGI) and Livox drivers, with no vendor SDK or ROS needed;
  - the `.rpk` session format with a crash-tolerant reader and frame index;
  - `rig-pcap2rec` and `rig-dump`.
- **rigd recorder:**
  - record and preview modes;
  - checks for busy ports and free disk space;
  - PTP sync tracking per stream;
  - a lossy live tap with batching;
  - a status file.
- **rigpy** Python bindings: sessions, decoding, live assembly, `TapReader`.
- **Lynx Recorder app (PySide6):**
  - **screens:** Live & Record, Replay (frame by frame, slow and fast), Calibrate (lidar–lidar self-calibration),
    Sync and Devices;
  - **3D view:** GPU point viewport with rviz2-style colour options;
  - **look:** ZED-tools style UI with light violet, Black and White modes, and the app icon.
- **PTP:** the app starts `ptp4l` when it opens and stops it on close, through a narrow root helper (pkexec and polkit);
  failed Sync checks get Fix buttons.
- **Packaging:** `.deb` packages for Ubuntu 22.04 and 24.04, built and tested in clean containers; `install.sh` and
  `uninstall.sh`; README with troubleshooting.

[Unreleased]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.8...HEAD
[0.4.8]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.7...v0.4.8
[0.4.7]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.6...v0.4.7
[0.4.6]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.5...v0.4.6
[0.4.5]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.4...v0.4.5
[0.4.4]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.3...v0.4.4
[0.4.3]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.2...v0.4.3
[0.4.2]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.1...v0.4.2
[0.4.1]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.4.0...v0.4.1
[0.4.0]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/lynx-robotics-lab/lynx-recorder/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/lynx-robotics-lab/lynx-recorder/releases/tag/v0.1.0
