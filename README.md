<p align="center">
  <img src="docs/brand/lynx-recorder-icon-256.png" alt="Lynx Recorder" width="96">
</p>

<h1 align="center">Lynx Recorder</h1>

Lynx Recorder is a Linux desktop app for recording raw, time-synced data from a multi-sensor lidar rig, for later SLAM and odometry work. It records a **Hesai Pandar40P** and a **Livox Mid-360** (with its built-in IMU) at full rate, with the PC acting as the PTP master for both lidars. You get a live fused point-cloud view, a replay viewer for finished recordings, Livox-to-Hesai self-calibration, and a Sync tab that shows whether the clocks are locked and fixes the network and PTP setup for you. The recorder runs as its own process, so a recording keeps going if the window is closed or crashes.

## Features

- **Live preview and recording:** fused Hesai + Livox point cloud, IMU strip, per-sensor rate, packets per second, PTP offset and packet loss. Record and Stop with a session name.
- **Raw, lossless recordings:** the packets as they arrived, each stamped with the host receive time, the sensor's own time and a per-packet sync flag. A crash loses at most the last 0.5 s.
- **Replay:** recording library, 3D viewer (fused, Hesai or Livox), timeline with dropouts and PTP state, stepping, playback and the IMU strip.
- **Calibrate:** Livox-to-Hesai extrinsic from live frames or a still segment of a recording. Nothing changes until you accept, and the history keeps every accepted result.
- **Sync tab:** PTP master clock, Hesai offset, Livox sync state, frame skew and system checks. Each failed check has a **Fix** button (network address, socket buffer, PTP start) that runs through a small root helper with no password prompt.
- **rviz2-style display options** on every viewport: colour by sensor, intensity, axis or height, gradients, range, point size and decay time.
- **Black and White themes**, and two Ubuntu releases supported from one source tree.

## Screenshots

<table>
  <tr>
    <td><img src="docs/ui-spec/screens-final/black_1_live.png" alt="Live"><br><sub><b>Live</b>: fused point cloud, rates, Record</sub></td>
    <td><img src="docs/ui-spec/screens-final/black_2_replay.png" alt="Replay"><br><sub><b>Replay</b>: library, timeline, stepping</sub></td>
  </tr>
  <tr>
    <td><img src="docs/ui-spec/screens-final/black_3_calibrate.png" alt="Calibrate"><br><sub><b>Calibrate</b>: current and candidate extrinsic</sub></td>
    <td><img src="docs/ui-spec/screens-final/black_4_sync.png" alt="Sync"><br><sub><b>Sync</b>: PTP, offsets and Fix buttons</sub></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><img src="docs/ui-spec/screens-final/white_1_live.png" alt="Live, White theme" width="50%"><br><sub>The White theme (Live)</sub></td>
  </tr>
</table>

Every tab in both themes is in [`docs/ui-spec/screens-final/`](docs/ui-spec/screens-final/).

## Supported hardware and OS

| | |
|---|---|
| Lidars | Hesai Pandar40P (dual return, UDP 2368, PTC 9347); Livox Mid-360 (ports 56301 / 56401, control 56100 / 56101) |
| OS | Ubuntu 22.04 (jammy) and Ubuntu 24.04 (noble), amd64, with a desktop session |
| Python | The system Python (3.10 on 22.04, 3.12 on 24.04); the package carries its own virtual environment |
| Network | A wired NIC for the lidars, managed by NetworkManager (the address Fix uses `nmcli`). Software PTP timestamps work on any NIC |
| Graphics | OpenGL 3.3 (Mesa or the NVIDIA driver) |

## Install

Add the Lynx Recorder apt repository once (Ubuntu 22.04 or 24.04), then install with apt, which pulls in the dependencies (linuxptp, polkit, Qt runtime libraries):

```bash
BASE=https://github.com/lynx-robotics-lab/lynx-recorder/releases/download/apt-$(. /etc/os-release; echo $VERSION_CODENAME)
sudo curl -fsSLo /usr/share/keyrings/lynx-recorder.gpg $BASE/lynx-recorder.gpg
echo "deb [signed-by=/usr/share/keyrings/lynx-recorder.gpg] $BASE/ ./" | sudo tee /etc/apt/sources.list.d/lynx-recorder.list
sudo apt update && sudo apt install lynx-recorder
```

Upgrades then come with `sudo apt update && sudo apt upgrade`. Without the repository, download the `.jammy` or `.noble` deb from the [latest GitHub Release](https://github.com/lynx-robotics-lab/lynx-recorder/releases/latest) and run `sudo apt install ./<file>.deb`.

The installer adds the user who ran `sudo` to the `lynx-recorder` group. **Log out and in again** (reboot if user lingering is on: `loginctl show-user $USER -p Linger`) so the group is active: its members run the Sync tab's Fix buttons without a password. Other users: `sudo usermod -aG lynx-recorder USER`. Then start **Lynx Recorder** from the application menu, or run `lynx-recorder`. Check an install with `lynx-recorder --self-test`. What changed in each version: [CHANGELOG.md](CHANGELOG.md).

The package installs the app and its private Python environment in `/opt/lynx-recorder`, the command in `/usr/bin`, the root helper in `/usr/libexec/lynx-recorder`, a polkit rule, a `lynx-ptp4l@.service` systemd template (never enabled at boot) and a linuxptp config. It does **not** change your network settings; the app does that, on request (see below). Your settings (`~/.config/lynx-recorder`) and recordings are never touched by installing, upgrading or removing.

To remove: `sudo apt remove lynx-recorder`. To also drop the group, the helper's settings and the config files: `sudo apt purge lynx-recorder`.

> `install.sh` and `uninstall.sh` in the repository root are a **developer fallback**: `sudo ./install.sh` builds from source and installs to the same locations without a package. Use the `.deb` for everything else.

## First-time rig setup

1. **Lidar addresses.** The app expects the Hesai at **192.168.1.201** and the Livox at **192.168.1.3**. If yours differ, press **Configure** on the Devices tab and enter them; that changes what the app uses, not the lidars. When a preview or recording starts the app sets the Hesai clock source to PTP, sync angle 0 and UDP sequence on, and tells the Livox to stream to the PC.
2. **Host address.** The PC needs **192.168.1.100/24** on the NIC the lidars are plugged into (through a switch). Do not set this by hand: on the **Sync** tab press **Fix** on the "Rig address ... not on any interface" row and the app adds the address with NetworkManager (`nmcli`, as an extra address on the NIC's connection, so an existing LAN address keeps working).
3. **Socket buffers.** Press **Fix** on the "Receive buffer limit" row: it raises `net.core.rmem_max` to 16 MB so no packets are dropped at 3,600 packets/s.
4. **PTP.** When the app opens it starts `ptp4l` on the rig NIC (software timestamping, no password). The Sync tab and the top bar say "Waiting for PTP lock" until the Hesai is locked and the Livox is synced, usually in 20 to 30 seconds. When the app closes it stops `ptp4l` again, unless **Keep PTP running after closing** is ticked in the gear menu, or a recording is still running in the background. `ptp4l` is a system service: if the app crashes it keeps running and the next launch reuses it.
5. **Optional NIC pin.** If a machine has several NICs, a root-owned file `/etc/lynx-recorder/rig-nic` containing one NIC name (for example `enp5s0`) limits the helper to that NIC. Without the file the helper accepts any physical NIC.

Check the Sync tab: every row green means the rig is ready.

## Quick start

- **Preview:** open the **Live** tab and press **Start preview** (or tick "Start live preview when the app opens" in the gear menu). The fused cloud, rates and IMU strip appear. Click a sensor name bottom-left to change its colour, or open the sliders button for the Display options.
- **Record:** type a session name on the Live tab and press **Record** (or **RECORD** in the footer). The button turns red; press **STOP RECORDING** to finish. If the lidars are not synced yet the app warns, and the recording flags its timestamps as unsynced.
- **Replay:** open **Replay**, pick a recording from the library and step or play through it. Switch between FUSED, HESAI and LIVOX.
- **Calibrate:** on **Calibrate**, press **Run calibration** on live frames (start the preview first, FUSED view on the Live tab) or on a still segment chosen on a recording's timeline. Compare CURRENT and CANDIDATE, then **Accept** to save. New recordings carry the active calibration.

## Recordings

Recordings go to `~/LidarRecordings` (change it in the gear menu), one folder per session named `<YYYY-MM-DD_HH-MM-SS>_<name>`:

```
session.json            metadata: sensors, start/end, packet counts, stop reason, final status
hesai.rpk               raw Hesai UDP payloads
livox_points.rpk        raw Livox point payloads
livox_imu.rpk           raw Livox IMU payloads
*.idx                   frame index cache (rebuilt if missing)
hesai_correction.dat    Hesai angle correction read from the lidar
calibration.json        the Livox-to-Hesai extrinsic in effect
events.jsonl            sync changes, dropouts, PTP status
```

Each record holds the packet, the host receive time (kernel timestamp), the sensor's own time and a sync flag (unknown, unsynced or PTP). Decoding happens at replay time, so nothing is lost to a decoder bug. The full layout is in [`docs/recording-format.md`](docs/recording-format.md); `rig-dump` turns a session into `.npy` files and `rig-pcap2rec` imports a pcap capture.

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| "Lidar not found", `rigd` exit code 4 | The Hesai or Livox does not answer: cable or switch, lidar not powered, or the PC has no address in 192.168.1.0/24 | Check the Sync tab. Press **Fix** on the "Rig address" row. Ping 192.168.1.201 and 192.168.1.3. Check the lidar IPs on the Devices tab |
| "Port busy", exit code 2 | Another program holds UDP 2368, 56301 or 56401: ROS drivers, PandarView, Livox Viewer | `rigd` names the programs holding the ports. Stop them (for example the ROS launch files) and start again |
| "Not synced" / PTP never locks | `ptp4l` is not running, runs on another NIC, or runs without `-S` (software timestamps) so the lidars never see a master; or the Hesai clock source is not PTP | Press **Fix** on the "PTP not running" row (starts `lynx-ptp4l@<nic>`, software timestamping). Check the NIC on the Sync tab. Wait 30 s. The app sets the Hesai clock source to PTP itself when it starts |
| Livox shows unsynced | The Livox clock is more than 10 ms off the PC, or it is in PTP holdover (it still reports PTP while drifting) | Let `ptp4l` run for 30 s so the Livox resynchronises. If it stays unsynced, power-cycle the Livox. Recordings keep flagging those packets as unsynced |
| Frames freeze or skip | The socket receive buffer is too small, or the tap drops frames while the GUI is busy | Press **Fix** on the "Receive buffer" row (16 MB). Keep the preview window visible and close heavy programs. Recording itself is not affected by view drops |
| Recording stopped by itself | Disk full: the app warns at 30 minutes of space and stops cleanly at 2 GB free (`stop_reason: disk_full`) | Free space or change the recordings folder (gear menu). The recording up to that point is complete |
| No 3D view, black viewport | OpenGL 3.3 unavailable: no GPU driver, a remote or virtual display | Install the GPU driver or Mesa (`sudo apt install libgl1-mesa-dri`). Run `glxinfo -B`. The app shows a message instead of points when GL fails |
| App does not start, or crashes at launch | PySide6 6.12 corrupts Python 3.10 reference counts; the package pins 6.11 on 22.04 | Use the supplied package or `scripts/dev-setup.sh`, which choose the right version. From source on Python 3.10 keep `PySide6-Essentials<6.12`. Run `lynx-recorder` in a terminal to see the error |
| SBG is not found, or another serial device gets probed | Serial ports are probed in order, and `ttyUSBn` numbers change with plug order | On the Devices tab press **Pin this device** on the SBG tile. This names the adapter `/dev/lynx-sbg` by its USB serial number (`sudo /usr/libexec/lynx-recorder/lynx-rig-helper serial pin sbg ttyUSB0` does the same); `serial unpin sbg` removes it. Adapters without a USB serial number cannot be pinned |
| Password prompts on Fix | The `lynx-recorder` group is not active in your session | `id -nG` must list `lynx-recorder`. Log out and in (a new terminal is not enough). Or `sudo usermod -aG lynx-recorder $USER` first |
| Remove everything | | `sudo apt purge lynx-recorder`. Your `~/.config/lynx-recorder` and recordings stay; delete them by hand if wanted. A secondary rig address added with `nmcli` is a NetworkManager setting: remove it in the network settings |

## Known limitations

- The Livox reports only a sync flag, with no offset number; the app judges it by comparing the sensor time with the PC clock (10 ms tolerance).
- Timestamps come from **software** timestamping on the PC. Hardware timestamping needs a NIC that supports it. Expect offsets within a few hundred microseconds.
- ZED / depth cameras, GPS + PPS timing and an external IMU come in later builds.
- amd64 only; Ubuntu 22.04 and 24.04 only.

## Build from source and test

Needs Rust (cargo), Python 3.10+ and a C toolchain.

```bash
scripts/dev-setup.sh                       # app/.venv with PySide6 + rigpy, and release builds of rigd and rig-tools
app/.venv/bin/lynx-recorder                # run it (starts rigd as a detached child)

cd core && cargo test --workspace          # Rust tests
LYNX_TESTING=1 app/.venv/bin/pytest app/tests     # app tests: offscreen, no lidars; they replay a pcap through rigd
```

Build the packages (Docker needed; each builds in a clean container of that release):

```bash
packaging/build-deb.sh ubuntu:22.04        # dist/lynx-recorder_0.4.5~jammy_amd64.deb
packaging/build-deb.sh ubuntu:24.04        # dist/lynx-recorder_0.4.5~noble_amd64.deb
packaging/test-deb.sh ubuntu:22.04         # install, self-test, remove, purge and lintian in a clean container
```

Try a Python change on a machine that has the deb installed, without building one (no sudo; the installed app is
untouched):

```bash
packaging/dev-push.sh USER@HOST            # then on HOST: lynx-recorder-dev, or "Lynx Recorder (dev)" in the app menu
packaging/dev-push.sh USER@HOST --rigd     # also this machine's release rigd
```

The dev copy shows `<version>+dev.<commit>` in the footer and logs to `~/.local/share/lynx-recorder-dev/app.log`;
`lynx-recorder-dev --remove` deletes it. A change to rigpy, the packaged config or the dependencies still needs a deb.

Screenshots: `app/.venv/bin/python -m lynx_recorder --shots docs/ui-spec/screens-final` (needs a display; it replays recorded data and never touches the lidars).

```
app/         Lynx Recorder desktop app (PySide6) and its tests
core/        Rust workspace: rig-proto, rig-rec, rig-sensors, rig-tools, rigd, rigpy
install/     helper, polkit, systemd, linuxptp config, launcher and desktop entry
packaging/   .deb build and test scripts
docs/        design.md, recording-format.md, brand/, ui-spec/
ci/          build and install tests in clean containers
```

## License

Proprietary, Lynx Robotics Lab.
