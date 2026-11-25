use clap::Parser;

#[derive(Parser)]
#[command(name = "rigd", version, about = "Lynx Recorder recorder")]
enum Cli {
    /// Record a session from the lidars. Exit codes: 0 ok, 1 other, 2 port busy, 3 disk full, 4 sensor not found or start failed.
    Record(rigd::record::Opts),
    /// Run the sensors, status and tap without recording (live view). Writes nothing but the status and pid files. Same exit codes.
    Preview(rigd::record::Live),
}

fn main() {
    // clap exits 2 on usage errors, which would read as "port busy": map them to 1.
    let cli = Cli::try_parse().unwrap_or_else(|e| {
        let _ = e.print();
        std::process::exit(if e.use_stderr() { 1 } else { 0 })
    });
    std::process::exit(match cli {
        Cli::Record(o) => rigd::record::run(o),
        Cli::Preview(l) => rigd::record::preview(l),
    });
}
