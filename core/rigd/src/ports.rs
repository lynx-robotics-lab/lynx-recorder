//! Who holds a UDP port, from `/proc`.
use std::fs;

/// `(inode, uid)` of every IPv4/IPv6 UDP socket bound to local `port`. Non-empty means the port is busy,
/// even when `port_owners` can't name the holder (another user's `/proc/<pid>/fd` is unreadable).
pub fn port_sockets(port: u16) -> Vec<(u64, u32)> {
    let mut v = Vec::new();
    for f in ["/proc/net/udp", "/proc/net/udp6"] {
        let Ok(s) = fs::read_to_string(f) else { continue };
        for l in s.lines().skip(1) {
            // sl local_address rem_address st tx:rx tr:tm retrnsmt uid timeout inode ...
            let c: Vec<&str> = l.split_whitespace().collect();
            let Some(local) = c.get(1) else { continue };
            let p = local.rsplit(':').next().and_then(|h| u16::from_str_radix(h, 16).ok());
            if p == Some(port) {
                if let (Some(Ok(uid)), Some(Ok(inode))) = (c.get(7).map(|x| x.parse()), c.get(9).map(|x| x.parse())) {
                    v.push((inode, uid));
                }
            }
        }
    }
    v
}

/// `(pid, comm)` of every process with an fd on a UDP socket bound to `port` (processes, not threads).
pub fn port_owners(port: u16) -> Vec<(u32, String)> {
    let targets: Vec<String> = port_sockets(port).iter().map(|(i, _)| format!("socket:[{i}]")).collect();
    let mut out = Vec::new();
    if targets.is_empty() {
        return out;
    }
    for e in fs::read_dir("/proc").into_iter().flatten().flatten() {
        let Some(pid) = e.file_name().to_str().and_then(|s| s.parse::<u32>().ok()) else { continue };
        let Ok(fds) = fs::read_dir(e.path().join("fd")) else { continue };
        let owns = fds.flatten().any(|fd| fs::read_link(fd.path()).is_ok_and(|l| targets.iter().any(|t| l.as_os_str() == t.as_str())));
        if owns {
            let comm = fs::read_to_string(e.path().join("comm")).unwrap_or_default();
            out.push((pid, comm.trim().to_string()));
        }
    }
    out
}

/// One line per busy port naming its holders; empty if every port is free.
pub fn busy_report(ports: &[u16]) -> Vec<String> {
    let mut out = Vec::new();
    for &p in ports {
        let socks = port_sockets(p);
        if socks.is_empty() {
            continue;
        }
        let owners = port_owners(p);
        let who = if owners.is_empty() {
            let uids: Vec<String> = socks.iter().map(|(_, u)| format!("uid {u}")).collect();
            format!("unknown process ({})", uids.join(", "))
        } else {
            owners.iter().map(|(pid, comm)| format!("pid {pid} ({comm})")).collect::<Vec<_>>().join(", ")
        };
        out.push(format!("UDP port {p} is held by {who}"));
    }
    out
}
