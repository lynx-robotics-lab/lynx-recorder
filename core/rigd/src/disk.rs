use std::path::Path;

/// Bytes available to an unprivileged writer on `path`'s filesystem; 0 if `statvfs` fails
/// (e.g. the drive vanished), which stops the recording as disk full rather than writing blind.
pub fn free_bytes(path: &Path) -> u64 {
    nix::sys::statvfs::statvfs(path).map_or(0, |s| s.blocks_available() as u64 * s.fragment_size() as u64)
}
