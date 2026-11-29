use rig_rec::STREAMS;
use rig_tools::convert::convert;
use std::path::Path;
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() != 3 {
        eprintln!("usage: rig-pcap2rec <in.pcap> <out_root> <name>");
        std::process::exit(2);
    }
    let t = Instant::now();
    match convert(Path::new(&a[0]), Path::new(&a[1]), &a[2]) {
        Ok(s) => {
            let per: Vec<String> = STREAMS
                .iter()
                .enumerate()
                .filter(|(_, st)| st.port.is_some())
                .map(|(i, st)| format!("{}={} (malformed {})", st.name, s.packets[i], s.malformed[i]))
                .collect();
            println!(
                "{}: {} | pcap frames={} udp={} skipped={} | {:.1}s",
                s.dir.display(),
                per.join(" "),
                s.pcap.frames,
                s.pcap.udp,
                s.pcap.skipped,
                t.elapsed().as_secs_f64()
            );
        }
        Err(e) => {
            eprintln!("rig-pcap2rec: {e}");
            std::process::exit(1);
        }
    }
}
