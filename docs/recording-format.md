# Recording format (v1)

`session.json` `format` is 1. No sessions have been released yet, so the changes made in the final review
(the `.idx` trailer, `final_status`, the `host_rx_ns` event field, the `ptp_status` event, Hesai import
sync 0) stay in v1. They are listed at the end.

All integers are little-endian. "Host ns" means host `CLOCK_REALTIME` in nanoseconds since the Unix epoch.

## Session folder

```
<root>/<YYYY-MM-DD_HH-MM-SS>_<name>/    UTC start time
  session.json           metadata; rewritten atomically (tmp file, fdatasync, rename)
  hesai.rpk              stream files, one per stream in the table below
  livox_points.rpk
  livox_imu.rpk
  <stream>.idx           frame index cache, rebuilt from the .rpk when missing or stale
  hesai_correction.dat   Hesai angle-correction CSV read from the lidar over PTC at start
  hesai_lidar_config.json  Hesai CGI lidar_config at start
  calibration.json       copy of `$XDG_CONFIG_HOME/lynx-recorder/calibration.json` (default `~/.config/lynx-recorder/`), or `null`
  events.jsonl           one JSON event per line
```

Streams (`rig_rec::STREAMS`, the single source for names, kinds and ports):

| name | kind | host UDP port | content |
|---|---|---|---|
| `hesai` | 0 | 2368 | raw Pandar40P UDP payloads (1262 or 1266 bytes) |
| `livox_points` | 1 | 56301 | raw Mid-360 point UDP payloads |
| `livox_imu` | 2 | 56401 | raw Mid-360 IMU UDP payloads |

ZED cameras (`rigd --zed SERIAL:RES:FPS`) are recorded by their own `lynx-zed` process into the same folder:
`zed_<serial>.svo2` (H.265 images), `zed_<serial>_imu.rpk` (kind 5) and `zed_<serial>_frame.rpk` (kind 6),
payloads as in `app/lynx_recorder/zed/capture.py`. They are not in `rig_rec::STREAMS`: rigd lists them in
`streams` at finish (only files that exist and open), and adds a `sensors` entry `zed_<serial>` whose `streams`
are those names and whose `settings` hold `serial`, `resolution`, `fps`, `svo2` (first file), `svo2_parts` and
`final_status`. A camera process restarted during a recording writes `zed_<serial>_r<n>` files, all listed.

## `.rpk` stream file

8 bytes of magic `RIGPK001`, then records:

```
[u64 host_rx_ns][u64 sensor_ts_ns][u8 sync][u8 kind][u16 len][len bytes payload]
```

- `host_rx_ns`: kernel receive time (SO_TIMESTAMPNS), host ns.
- `sensor_ts_ns`: the packet's own timestamp (Hesai: UTC fields plus microseconds; Livox: header
  timestamp). It is 0 when the packet could not be parsed. Such records are still stored raw.
- `sync`: 0 unknown, 1 unsynced, 2 PTP. Hesai uses the PTP lock state at receive time (see the `sync_change` row below: `Tracking`/`Locked` within 1 ms, held 5 s). A Livox
  packet is 2 only if `time_type` is 1 AND `|sensor_ts_ns - host_rx_ns| <= 10 ms`
  (`rig_proto::livox_sync_code`, `LIVOX_SYNC_TOLERANCE_NS`); otherwise 1. A Mid-360 in PTP holdover
  keeps reporting `time_type` 1 while its clock drifts (about -43 ms seen live, against about
  -1.2 ms when truly synced), so `time_type` alone is not proof. The PC is the PTP grandmaster, so
  its CLOCK_REALTIME is master time, and 10 ms covers network and stack latency with a wide margin.
  The per-packet code is exact, with no smoothing, and is authoritative; the status and
  `sync_change` events below are debounced and can transiently disagree with it. Sessions imported from pcap (`stop_reason`
  `import`) store Hesai with sync 0, because a capture cannot prove the lidar was locked. Imported
  Livox records use the same rule with the pcap timestamp as the receive time. Replayed Livox data
  (`rigd` replay sources) is stamped with the current time while its sensor times come from the
  capture, so it is sync 1.
- `kind`: see the stream table.

Records are flushed and fdatasynced every 0.5 s. A crash loses at most the unflushed tail, and the
reader ignores a torn final record.

## `.idx` frame index

A cache. One 32-byte entry per frame, then an 8-byte trailer:

```
entry:   [u64 frame_no][u64 offset][u64 sensor_ts_ns][u64 host_rx_ns]   (offset = record start in the .rpk)
trailer: [u64 data_end]   offset just past the last complete record when the index was built
```

- Frames: Hesai splits at the 0° azimuth crossing. Livox points use 100 ms periods of sensor time,
  skipping records with `sensor_ts_ns` 0. Livox IMU makes one entry every 20 records.
- It is written to a temp file in the same folder, fdatasynced, then renamed.
- It is trusted only for a closed session (`ended_utc` set), when its length is `32·n + 8` and its
  trailer equals the stream's current `data_end`. Otherwise it is rebuilt and rewritten. Live sessions
  never read or write it.
- A file written before the trailer existed (`32·n` bytes) fails the length check and is rebuilt.
- For such a session `SessionReader::open` starts the stream scan at the trailer's `data_end` instead of the file start (`StreamReader::open_trusting`), so opening does not read the whole `.rpk`.

## `session.json`

| field | meaning |
|---|---|
| `format` | 1 |
| `app_version` | rigd version |
| `name`, `created_utc`, `ended_utc` | `ended_utc` is null until a clean finish (RFC 3339, ms, UTC) |
| `stop_reason` | null while recording, then `user` (SIGINT/SIGTERM), `duration` (`--duration` reached), `disk_full` (free space at or below the minimum, or ENOSPC), `error` (other write failure or writer panic), or `import` (made by `rig-pcap2rec`) |
| `clock_source` | `pc_ptp` |
| `sensors[]` | `id`, `model`, `ip`, `firmware`, `settings`, `streams` (stream names as in the table) |
| `streams` | `{name: {file, kind, packets, bytes}}`, filled at finish. An unfinished session has `{}`, and readers then discover `*.rpk` files. |
| `calibration` | contents of `calibration.json` or null |
| `notes` | free text, including setup or write failures |

`sensors[].settings` holds the driver's snapshot. For the Hesai that is `lidar_config`, `device_info`,
`correction_csv`, `meta_errors`, and the configure results `config_before`, `config_after` and
`configure_errors`. For the Livox it is `acks`, `discovery` and `fw_type`. Both may also have
`rcvbuf_actual`. At finish rigd adds:

- `final_status`: the sensor's status after it stopped, holding `connected`, `packets`, `malformed`,
  `lost`, `loss_exact` (true when counted from sequence numbers, false when estimated), `sync`,
  `last_rx_ns`, `rcvbuf_actual`, `stalled_ns`, `last_ptp`, `errors` and `recent_errors`. The Livox
  also has `points_last_rx_ns` and `imu_last_rx_ns` (per-stream receive times, 0 = none; its
  `last_rx_ns` is the later of the two). `sync` is
  an object: `{"state": "unknown" | "unsynced" | "ptp_synced"}`, or
  `{"state": "ptp_locked", "offset_ns": N}` (`N` is null when the CGI gave no offset). `last_ptp` is `[state, offset_ns | null]` or null.

## `events.jsonl`

Every event has `event` (its type) and `host_rx_ns` (host ns when it was observed). Events about one
sensor also have `sensor` (`hesai` or `livox`). Dropout events name a stream for the Livox
(`livox_points` or `livox_imu`), because its two streams can fail separately.

| event | fields | when |
|---|---|---|
| `dropout_start` | `sensor` (`hesai`, `livox_points` or `livox_imu`), `host_rx_ns` = last packet's receive time (the recording start when `never_received`), `never_received` (only when true) | nothing from the sensor (Livox: from that stream) for more than 250 ms. An IMU-only outage raises a `livox_imu` dropout while points keep flowing. A sensor that never sends counts from the recording start, after a further 1 s grace, with `never_received: true`. Not raised while the sensor is blocked on our own backlog. |
| `dropout_end` | `sensor`, `host_rx_ns`, `gap_ms`, `open` (only when true) | the next packet arrives, or at stop for an outage still open (`open: true`, `gap_ms` measured to the stop) |
| `sync_change` | `sensor: "hesai"`, `state`: `unknown`, `unsynced` or `ptp_locked` | the Hesai lock state changes. It is locked when the CGI reports `Tracking` or `Locked` (case-insensitive prefix) with \|offset\| <= 1 ms (`HESAI_PTP_TOLERANCE_NS`) held for 5 s. A state with no offset part counts as good and the state decides. Any other state (e.g. `Frozen`, seen when the master is gone), an offset over 1 ms, or an unreachable CGI (`unknown`) downgrades at once. 1 ms because `ptp4l -S` software timestamping gave offsets with median 1.9 µs, p99 47 µs and max 130 µs live. |
| `sync_change` | `sensor: "livox"`, `state`: `ptp` or `unsynced`, `time_type` (raw header value of the packet that triggered it), `offset_ms` (sensor minus host, float, same packet; null when the packet has no sensor timestamp) | the reported Livox sync state changes. The first packet reports the initial state at once. The debounce is asymmetric, so PTP is never claimed longer than needed. Points and IMU packets are tracked in separate windows. Downgrade (`ptp` to `unsynced`): as soon as unsynced packets (per-packet sync 1) are more than 50% of either stream's sliding 200 ms window, or at once for a single packet more than 20 ms (2x tolerance) from the host. Upgrade (`unsynced` to `ptp`): every packet of every active stream synced for 1 s (a stream silent for over 1 s, or never seen, does not block it). The status `sync` follows the same state. Per-packet record codes stay authoritative; this state can lag or briefly disagree with them. |
| `ptp_status` | `sensor: "hesai"`, `state` (raw CGI state, e.g. `Tracking`), `offset_ns` (null when the CGI gives none) | every second, whatever the lock state. Both fields are null when there is no reading (CGI unreachable, not polled yet, or a replay source). |
| `disk_warning` | `free_bytes`, `eta_full_s` | once, when the write rate predicts the disk stop within 30 minutes |

## Live interfaces

These belong to a running `rigd`, not to the session folder.

### `rigd preview`

`rigd preview` takes the sensor flags of `rigd record` but not `--root`, `--name` or
`--min-free-bytes`. It does the same port check, Livox discovery and start, and configures the Hesai
(PTP clock, sync angle, UDP sequence) unless `--no-configure` is passed. It has the same status, tap,
exit codes and signal handling, but creates no session and writes nothing to disk except the status,
pid and correction files below. Its status lines have `"mode": "preview"`, `bytes` 0,
`session_dir`, `free_bytes` and `eta_full_s` null, and it never stops as `disk_full`.

### Status line and `--status-file`

Every second rigd prints one JSON line on stdout. With `--status-file <path>` it also writes the
same JSON to `<path>` (written to `<path>.<pid>.tmp` in the same folder, then renamed, so a reader
never sees a torn file). The file's `state` field goes through:

- `starting`: written right after argument parsing, before the port check, configure and discovery.
  It holds only `state`, `pid` and `mode` until the sensors have started (this can take seconds).
- `running`: the full status below, every second.
- `stopping`: written once when a stop begins (signal, `--duration`, disk full, writer error), before
  the sensors are stopped and the session is finalized. It holds `pid`, `mode`, `session_dir`,
  `started_utc`, `hesai_correction` and `stop_reason` (the reason so far, as in `session.json`).
- At exit 0 (normal end, `--duration`, SIGINT/SIGTERM, Ctrl+C during setup) the file is removed.
- At any other exit code (port busy, sensor failure, disk full, error) it is rewritten as
  `{"state": "failed", "pid", "mode", "exit_code": N, "error": "..."}` and kept for the UI. `error` holds
  the last few diagnostics joined with `; ` (for exit 2, the port holders), or `exit N` when there
  were none. When a session had been created, it also has `session_dir`, and `stop_reason` once known
  (e.g. `disk_full`), so the UI can find the session.

The file is only removed while it still names this pid. If at start the status file names another
rigd that is still running (`/proc/<pid>/comm` is `rigd`), this rigd never writes or removes it: no
`starting`, no status lines, no `failed`, and no correction file (`hesai_correction` null). It reports
that on stderr and keeps running or exits on its own; its exit code is the only signal. A SIGKILL leaves the file behind, so check that `pid` is alive. The
first failure to write the file is reported on stderr; later ones are silent.

| field | meaning |
|---|---|
| `t` | host time, seconds (float) |
| `hesai`, `livox` | the sensor's status (fields as in `final_status`), null when the sensor is off |
| `state` | `running` (see above for `starting` and `failed`) |
| `bytes` | bytes written to the session so far (0 in preview) |
| `free_bytes` | free bytes on the recordings root's filesystem (0 if it cannot be read, which stops the recording as `disk_full`); null in preview |
| `eta_full_s` | seconds until the disk stop at the write rate of the last 10 s; null in preview, and while nothing was written in that window |
| `stalled` | a sensor was blocked on the writer since the previous line, or the writer's queue is 90% full |
| `tap_dropped` | records (packets) the tap dropped since start (0 without `--tap`) |
| `tap_sndbuf` | the tap socket's `SO_SNDBUF` in bytes as the kernel granted it (it caps the 4 MiB rigd asks for at `net.core.wmem_max`, then doubles it); null without `--tap` |
| `pid` | rigd's process id |
| `mode` | `record` or `preview` |
| `session_dir` | the session folder being written, null in preview |
| `started_utc` | when sensors were up and the session (or preview) started, RFC 3339 ms UTC |
| `hesai_correction` | absolute path of `hesai_correction.csv` (below), or null without a Hesai, a status file of its own, or a correction |
| `zed` | per `--zed` camera (key: serial), lynx-zed's own status (`fps`, `dropped`, `imu_hz`, `temperature_c`, `exposure_us`, `link_mbps`, `imu_quat_xyzw`, `error`, ...; see capture.py), its `state` turned `stale` when the process is gone or silent for 2 s, plus `supervisor` (`running`, `restarting`, `gave_up`), `restarts`, `last_exit`, `child_pid`, `name` |
| `sensors` | per running sensor, a compact summary for the UI (null = not known yet, never guessed): Hesai `{model, ip, firmware, spin_code, spin_rpm, clock_source, return_mode}` (codes as the sensor reports them; `spin_rpm` is set only for `spin_code` `"2"`, 600 RPM; `return_mode` only if the config has `ReturnMode`), Livox `{model, ip, serial, fw_type}`; a replay reports `model: "replay"` and nulls |

With `--status-file`, once the sensors have started rigd writes the Hesai angle-correction CSV it read
(over PTC; with `--replay-correction` for a replay) to `hesai_correction.csv` in the status file's
folder (tmp then rename), so a live viewer can decode the tap. Record mode writes it too, besides the
session's `hesai_correction.dat`. It is left in place at exit and overwritten by the next run.

`--pid-file <path>` gets rigd's pid and a newline (same tmp-then-rename write) once the port check
and Livox discovery have passed, just before the sensors start. A rigd refused for a busy port never
writes it. It is removed at exit whatever the exit code, only while it still holds this pid.

### `--tap <path>`

A lossy live copy of every packet, for a viewer. The reader binds a Unix `SOCK_DGRAM` socket at
`<path>`. rigd only sends to that path: it never creates, binds or unlinks it, so the tap starts
working whenever the reader binds and stops when it goes away. Each datagram is one or more records
back to back:

```
[u64 host_rx_ns][u64 sensor_ts_ns][u8 sync][u8 kind][u16 len][len bytes payload]   x 1..16
```

Each record is the 20-byte `.rpk` record header followed by the raw sensor payload; the fields and the
`kind` values are as in the `.rpk` file. A reader walks the datagram record by record until it is
used up. A reader that expects one record per datagram only sees the first. In record mode a packet goes
to the tap after it is written.

Batching: the sender thread flushes a datagram when it holds 16 records or 48 KB, or 2 ms after its
first record, whichever comes first (so at most 2 ms of added latency).

Recording never waits on the tap. Packets go to the sender thread through an 8192-packet queue, by a
non-blocking send. A full queue, or any send error on the non-blocking socket (EAGAIN when the reader
is behind, ENOENT or ECONNREFUSED when nobody is bound), drops the packets and counts every dropped
*record* (not datagram) in `tap_dropped`; a failed send drops its whole batch.

The socket's buffer is `SO_SNDBUF`: rigd asks for 4 MiB and the kernel caps the request at
`net.core.wmem_max`, then doubles it; the status field `tap_sndbuf` says what was granted. Each queued
datagram is charged its full size, so a 22 KB batch of 16 records costs about 23 KB. At the default
`wmem_max` (212992) the grant is 425984 bytes, about 18 batches (about 290 records, about 50 ms at the
rig's ~5,800 packets/s). With `wmem_max` at 4 MiB the grant is 8 MiB, about 350 batches (about 1 s;
`net.unix.max_dgram_qlen`, 512 by default, also caps the queue). The Sync tab's "tap send buffer" check
raises it. The reader must still drain the socket promptly, and from a thread that does not need the
Python GIL: a reader that decodes or draws on the same thread will see `tap_dropped` grow.
`rigpy.TapReader` does this in Rust.

## Changes made in the final review (still v1)

- `.idx` gained the 8-byte `data_end` trailer and atomic writes. Older 32·n-byte files are rebuilt.
- Events use `host_rx_ns` everywhere. rigd used to write `host_ns`.
- `ptp_offset` (logged only while locked) became `ptp_status` (every second, any state).
- Livox `sync_change` gained `state`.
- Livox sync requires clock agreement with the host (within 10 ms), not just `time_type` 1. `sync_change` is driven by that state, with an asymmetric debounce (fast downgrade, 1 s upgrade), and gained `offset_ms`.
- `dropout_start` can carry `never_received`.
- `sensors[].settings.final_status` was added.
- `SyncState` is serialized as a tagged object.
- Hesai records imported from pcap use sync 0 (they used to be 2).
- Livox dropout events name the stream (`livox_points`, `livox_imu`), not `livox`, and the Livox
  status has `points_last_rx_ns` and `imu_last_rx_ns`.
- `sensors[].streams` reports stream (file) names as recorded. The drivers used to report
  `hesai_point` or `livox_point`.
- The status line gained `sensors` (per-sensor meta for the UI), and rigd installs its SIGINT/SIGTERM handler before anything else, so an early stop is clean.
