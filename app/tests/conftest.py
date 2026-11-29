"""Shared fixtures: small synthetic sessions built by core/rig-tools/examples/mini_session.rs."""
import os
import pathlib
import subprocess

import pytest

os.environ["LYNX_TESTING"] = "1"  # honours LYNX_RIGD_EXTRA_ARGS (the --replay-pcap hook)
CORE = pathlib.Path(__file__).resolve().parents[2] / "core"


@pytest.fixture(scope="session", autouse=True)
def fresh_binaries():
    """Tests spawn the release rigd (and the mini_session generator): never run them against a stale build."""
    subprocess.run(["cargo", "build", "--release", "-p", "rigd", "-p", "rig-tools"], cwd=CORE, check=True, capture_output=True)


RIG_NET = "192.168.1."  # the lidars' subnet: no test may talk to it


@pytest.fixture(autouse=True)
def no_lidar_traffic(monkeypatch):
    """`system_checks` probes (ping, HTTP) say "unreachable" for the rig subnet, and any socket connect or send there raises."""
    import socket

    from lynx_recorder import system_checks as sc

    def hit(addr):
        if isinstance(addr, tuple) and str(addr[0]).startswith(RIG_NET):
            raise OSError(f"test tried to reach the lidar subnet: {addr}")

    def guard(real, addr_of):
        def wrapped(self, *a, **kw):
            hit(addr_of(a))
            return real(self, *a, **kw)
        return wrapped

    if "LYNX_RIGD_EXTRA_ARGS" not in os.environ:  # a rigd started without a replay would talk to the lidars: this makes it refuse to start
        monkeypatch.setenv("LYNX_RIGD_EXTRA_ARGS", "--no-hesai --no-livox --no-sbg")  # nor the SBG on this PC's USB
    monkeypatch.setattr(sc, "usb_scan", lambda: sc.usb.Scan([], []))
    from lynx_recorder.devices import screen as devices_screen  # nor the ZED on this PC: no SDK probe, no USB scan
    monkeypatch.setattr(devices_screen, "scan_cameras", lambda: {"sdk": True, "cameras": [], "usb": sc.usb.Scan([], []), "error": None})  # this PC's serial ports (an SBG) add no Sync checks
    monkeypatch.setattr(sc, "RIG_NIC_FILE", "/nonexistent/rig-nic")  # this PC's installed rig-nic must not pick the NIC
    monkeypatch.delenv("LYNX_HELPER", raising=False)  # tests that want a helper set a fake one; the real one is never used
    real_ping, real_http = sc.ping, sc.http_reachable
    monkeypatch.setattr(sc, "ping", lambda ip, *a, **k: False if ip.startswith(RIG_NET) else real_ping(ip, *a, **k))
    monkeypatch.setattr(sc, "http_reachable", lambda ip, *a, **k: False if ip.startswith(RIG_NET) else real_http(ip, *a, **k))
    for name, addr_of in (("connect", lambda a: a[0]), ("connect_ex", lambda a: a[0]), ("sendto", lambda a: a[-1])):
        monkeypatch.setattr(socket.socket, name, guard(getattr(socket.socket, name), addr_of))


def _build(out: pathlib.Path, *args: str) -> dict:
    """Runs the generator; returns {"pcap": Path, "session": Path}."""
    r = subprocess.run(
        ["cargo", "run", "-q", "--release", "-p", "rig-tools", "--example", "mini_session", "--", str(out), *args],
        cwd=CORE, check=True, capture_output=True, text=True,
    )
    pcap, session = r.stdout.split()
    return {"pcap": pathlib.Path(pcap), "session": pathlib.Path(session)}


@pytest.fixture(scope="session")
def mini_session_files(tmp_path_factory) -> dict:
    return _build(tmp_path_factory.mktemp("mini"))


@pytest.fixture(scope="session")
def mini_session_gap_files(tmp_path_factory) -> dict:
    return _build(tmp_path_factory.mktemp("mini_gap"), "--gap")


@pytest.fixture(scope="session")
def mini_session_boot(tmp_path_factory) -> pathlib.Path:
    """Same as mini_session, but the Livox (points and IMU) stamps time since its boot, not UTC: an unsynced Livox."""
    return _build(tmp_path_factory.mktemp("mini_boot"), "--livox-boot")["session"]


@pytest.fixture(scope="session")
def mini_session(mini_session_files) -> pathlib.Path:
    """3 s session: Hesai 10 Hz (31 frames, first and last partial), Livox points 30 frames, Livox points and IMU (200 Hz), Livox PTP-synced."""
    return mini_session_files["session"]


@pytest.fixture(scope="session")
def mini_session_gap(mini_session_gap_files) -> pathlib.Path:
    """Same, but with no Livox packets (points or IMU) in [0.5 s, 2.5 s) after the start."""
    return mini_session_gap_files["session"]


@pytest.fixture(scope="session")
def qapp():
    """One offscreen QApplication for the whole run, with the bundled fonts loaded."""
    import os

    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    from PySide6.QtWidgets import QApplication

    from lynx_recorder import fonts

    app = QApplication.instance() or QApplication([])
    fonts.load()
    return app


@pytest.fixture
def xdg(tmp_path, monkeypatch) -> pathlib.Path:
    """Scope QSettings and runtime files to a temp dir; returns the config home."""
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "config"))
    (tmp_path / "run").mkdir(mode=0o700)
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    from lynx_recorder import settings

    (tmp_path / "LidarRecordings").mkdir()  # default root: never this PC's real recordings
    monkeypatch.setitem(settings.DEFAULTS, "recordings_root", str(tmp_path / "LidarRecordings"))
    return tmp_path / "config"


@pytest.fixture(autouse=True)
def no_import(monkeypatch, tmp_path):
    """Never pick up this PC's real hesai_livox/extrinsic.json."""
    from lynx_recorder import calibration

    monkeypatch.setattr(calibration, "HESAI_LIVOX", tmp_path / "absent" / "extrinsic.json")
