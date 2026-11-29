//! Dump a stream's decoded frames as `.npy` files, same field names as `tools/fixture/dump_ros.py`.
use rig_proto::{decode_hesai, decode_livox_points, parse_hesai, parse_livox, HesaiCorrection, Point};
use rig_rec::{load_hesai_correction, stream_by_name, SessionReader, HESAI_CORRECTION_FILE, KIND_HESAI, KIND_LIVOX_POINTS, KIND_SBG};
use rig_tools::npy::{write_f32, write_i64, write_u64};
use std::path::Path;

/// Plain CSV or a raw PTC reply (header stripped).
fn load_correction(path: &Path) -> Result<HesaiCorrection, String> {
    let s = load_hesai_correction(path).map_err(|e| format!("{}: {e}", path.display()))?;
    HesaiCorrection::from_csv(&s).map_err(|e| format!("{}: {e}", path.display()))
}

fn run(a: &[String]) -> Result<(), String> {
    let (dir, stream, out) = (Path::new(&a[0]), a[1].as_str(), Path::new(&a[2]));
    let mut corr = None;
    let (mut from, mut to) = (0u64, u64::MAX);
    let mut it = a[3..].iter();
    while let Some(flag) = it.next() {
        let v = it.next().ok_or_else(|| format!("{flag} needs a value"))?;
        let ns = || v.parse::<u64>().map_err(|e| format!("{flag}: {e}"));
        match flag.as_str() {
            "--correction" => corr = Some(load_correction(Path::new(v))?),
            "--from-ns" => from = ns()?,
            "--to-ns" => to = ns()?,
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    let hesai = match stream_by_name(stream).map(|s| s.kind) {
        Some(KIND_HESAI) => true,
        Some(KIND_LIVOX_POINTS) => false,
        Some(KIND_SBG) => return dump_sbg(dir, out),
        _ => return Err(format!("cannot dump stream {stream:?} (hesai, livox_points or sbg)")),
    };
    if !hesai && corr.is_some() {
        return Err("--correction is only for the hesai stream".into());
    }
    if hesai && corr.is_none() {
        // Default: the correction rigd saved with the session.
        corr = Some(load_correction(&dir.join(HESAI_CORRECTION_FILE)).map_err(|e| format!("{e} (pass --correction <csv|ptc.bin>)"))?);
    }
    let r = SessionReader::open(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let sr = r.stream(stream).ok_or_else(|| format!("no stream {stream:?}"))?;
    let index = r.frame_index(stream);
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;

    // Frame i = records from index[i].offset up to index[i+1].offset; the last runs to the end.
    // Only frames with from <= sensor_ts_ns <= to are dumped (a full capture does not fit in RAM).
    let (mut x, mut y, mut z, mut inten) = (vec![], vec![], vec![], vec![]);
    let (mut offsets, mut stamps) = (vec![0i64], vec![]);
    let mut pts: Vec<Point> = Vec::new();
    let mut flush = |pts: &mut Vec<Point>, stamp: Option<u64>| {
        let Some(st) = stamp else { return };
        for p in pts.drain(..) {
            x.push(p.x);
            y.push(p.y);
            z.push(p.z);
            inten.push(p.intensity);
        }
        offsets.push(x.len() as i64);
        stamps.push(st);
    };
    let mut bad = 0u64; // records that failed to parse in dumped frames
    let mut next = 0; // index of the next frame start
    let mut keep: Option<u64> = None; // stamp of the current frame if it is dumped
    for (off, _, payload) in sr.iter() {
        if let Some(e) = index.get(next).filter(|e| e.offset == off) {
            flush(&mut pts, keep);
            keep = (from..=to).contains(&e.sensor_ts_ns).then_some(e.sensor_ts_ns);
            next += 1;
        }
        if keep.is_none() {
            continue; // before the first frame, or outside the window
        }
        let parsed = match &corr {
            Some(c) => parse_hesai(payload).map(|p| decode_hesai(&p, c, &mut pts)).is_ok(),
            None => parse_livox(payload).map(|p| decode_livox_points(&p, &mut pts)).is_ok(),
        };
        bad += !parsed as u64;
    }
    flush(&mut pts, keep);
    if next != index.len() {
        return Err(format!("index has {} frames but only {next} offsets matched records", index.len()));
    }
    let w = |n: &str| out.join(format!("{n}.npy"));
    let io = |e: std::io::Error| e.to_string();
    write_u64(&w("stamp_ns"), &stamps).map_err(io)?;
    write_i64(&w("offsets"), &offsets).map_err(io)?;
    for (n, v) in [("x", &x), ("y", &y), ("z", &z), ("intensity", &inten)] {
        write_f32(&w(n), v).map_err(io)?;
    }
    println!("{stream}: {bad} unparseable records; {} of {} frames, {} points -> {}", stamps.len(), index.len(), x.len(), out.display());
    Ok(())
}

/// `sbg`: per-record `host_rx_ns`, `sensor_ts_ns` and `msg` (class << 8 | id) as .npy, plus a summary: frames per
/// log, and whether host time never goes back and device time rises within each log.
fn dump_sbg(dir: &Path, out: &Path) -> Result<(), String> {
    let r = SessionReader::open(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let sr = r.stream("sbg").ok_or("no stream \"sbg\"")?;
    let (mut host, mut dev, mut msg) = (vec![], vec![], vec![]);
    let mut per: std::collections::BTreeMap<u16, (u64, u64, u64)> = Default::default(); // frames, device-time steps back, last ts
    let (mut host_back, mut bad) = (0u64, 0u64);
    for (_, h, p) in sr.iter() {
        if p.len() < 9 || p[0] != 0xFF || p[1] != 0x5A {
            bad += 1;
            continue;
        }
        let m = (p[3] as u16) << 8 | p[2] as u16;
        host_back += host.last().is_some_and(|&l| h.host_rx_ns < l) as u64;
        let e = per.entry(m).or_default();
        e.0 += 1;
        e.1 += (e.2 != 0 && p[3] == 0 && h.sensor_ts_ns <= e.2) as u64;
        e.2 = h.sensor_ts_ns;
        host.push(h.host_rx_ns);
        dev.push(h.sensor_ts_ns);
        msg.push(m as i64);
    }
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let io = |e: std::io::Error| e.to_string();
    write_u64(&out.join("host_rx_ns.npy"), &host).map_err(io)?;
    write_u64(&out.join("sensor_ts_ns.npy"), &dev).map_err(io)?;
    write_i64(&out.join("msg.npy"), &msg).map_err(io)?;
    let span = |v: &[u64]| v.last().zip(v.first()).map_or(0.0, |(b, a)| b.saturating_sub(*a) as f64 / 1e9);
    println!("sbg: {} frames, {bad} not sbgECom, host span {:.1} s, host time steps back: {host_back}", host.len(), span(&host));
    for (m, (n, back, _)) in per {
        println!("  class {:#04x} id {:3}: {n:6} frames ({:.1} Hz), device time steps back: {back}", m >> 8, m & 0xFF, n as f64 / span(&host).max(1e-9));
    }
    Ok(())
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() < 3 {
        eprintln!("usage: rig-dump <session_dir> <stream> <out_dir> [--correction <csv|ptc.bin> (hesai; default <session_dir>/hesai_correction.dat)] [--from-ns N] [--to-ns N]");
        std::process::exit(2);
    }
    if let Err(e) = run(&a) {
        eprintln!("rig-dump: {e}");
        std::process::exit(1);
    }
}
