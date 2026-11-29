import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path

import pytest

HELPER = Path(__file__).resolve().parents[1] / "helper" / "lynx-rig-helper"
UUID = "12345678-1234-1234-1234-123456789abc"


@pytest.fixture
def h(monkeypatch, tmp_path):
    loader = importlib.machinery.SourceFileLoader("righelper", str(HELPER))
    mod = importlib.util.module_from_spec(importlib.util.spec_from_loader("righelper", loader))
    loader.exec_module(mod)
    net = tmp_path / "net"
    (net / "enp5s0" / "device").mkdir(parents=True)  # physical
    (net / "lo").mkdir()
    (net / "br0").mkdir()  # virtual: no "device"
    monkeypatch.setattr(mod, "SYS_NET", str(net))
    monkeypatch.setattr(mod, "SYSCTL_CONF", str(tmp_path / "90.conf"))
    monkeypatch.setattr(mod, "SYSCTL_LOCK", str(tmp_path / "lock"))
    monkeypatch.setattr(mod, "RIG_NIC_FILE", str(tmp_path / "rig-nic"))
    monkeypatch.setattr(mod, "ROOT_UID", os.getuid())  # tests can't chown to root
    monkeypatch.setattr(os, "fchown", lambda fd, u, g: mod.chowns.append((u, g)))
    mod.chowns = []
    old_umask = os.umask(0o022)
    mod.calls = []
    mod.replies = {}

    def fake(argv):
        mod.calls.append(argv)
        return mod.replies.get(tuple(argv[:3]), (0, ""))

    monkeypatch.setattr(mod, "run", fake)
    yield mod
    os.umask(old_umask)


def go(h, capsys, *a):
    rc = h.main(list(a))
    return rc, json.loads(capsys.readouterr().out)


@pytest.mark.parametrize("nic", ["enp5s0;rm", "nope", "..", ".", "a" * 16, "$(id)", "enp5s0 x", "", "lo", "br0", "-enp5s0", "enp5s0\n", "../net/enp5s0"])
def test_bad_nic(h, capsys, nic):
    for args in (("ptp", "start", nic), ("net", "ensure", nic, "192.168.1.100/24")):
        rc, out = go(h, capsys, *args)
        assert rc == 1 and not out["ok"]
    assert h.calls == []


@pytest.mark.parametrize("ip", ["8.8.8.8/24", "192.169.1.1/24", "172.32.0.1/16", "192.168.1.100", "192.168.1.100/33",
                                "192.168.1.100/255.255.255.0", "192.168.1.100/24;id", "192.168.001.100/24", "127.0.0.1/8",
                                "192.168.1.1/31", "::1/64", "172.16.0.1/8", "192.168.1.1/8", "10.0.0.0/8", "192.168.1.0/24",
                                "192.168.1.255/24", "192.168.1.100/24\n", "172.16.0.1/11"])
def test_bad_ip(h, capsys, ip):
    rc, out = go(h, capsys, "net", "ensure", "enp5s0", ip)
    assert rc == 1 and not out["ok"] and h.calls == []


@pytest.mark.parametrize("what", ["rmem", "wmem"])
@pytest.mark.parametrize("n", ["0", "-1", "212991", "536870913", "99999999999", "1e6", "16 ", "abc", ""])
def test_bad_buffer_size(h, capsys, what, n):
    rc, out = go(h, capsys, "sysctl", what, n)
    assert rc == 1 and not out["ok"] and h.calls == []
    assert not os.path.exists(h.SYSCTL_CONF)


def test_usage(h, capsys):
    for a in ([], ["ptp"], ["ptp", "bogus", "enp5s0"], ["rm", "-rf", "/"], ["ptp", "start", "enp5s0", "x"]):
        assert go(h, capsys, *a)[0] == 1


def test_ptp_start_stop(h, capsys):
    rc, out = go(h, capsys, "ptp", "start", "enp5s0")
    assert rc == 0 and out["ok"] and out["action"] == "ptp start"
    go(h, capsys, "ptp", "stop", "enp5s0")
    assert h.calls == [["/usr/bin/systemctl", "start", "lynx-ptp4l@enp5s0.service"],
                       ["/usr/bin/systemctl", "stop", "lynx-ptp4l@enp5s0.service"]]


def test_ptp_start_failure(h, capsys):
    h.replies[("/usr/bin/systemctl", "start", "lynx-ptp4l@enp5s0.service")] = (1, "boom")
    rc, out = go(h, capsys, "ptp", "start", "enp5s0")
    assert rc == 1 and not out["ok"]


def test_ptp_status(h, capsys):
    ours = "42 /usr/sbin/ptp4l -f /etc/linuxptp/lynx-ptp4l.conf -i enp5s0"
    h.replies[("/usr/bin/systemctl", "is-active", "lynx-ptp4l@enp5s0.service")] = (0, "active\n")
    h.replies[("/usr/bin/pgrep", "-a", "-x")] = (0, ours + "\n")
    h.replies[("/usr/sbin/pmc", "-u", "-b")] = (0, "RESPONSE MANAGEMENT PORT_DATA_SET\n\t\tportState MASTER\n")
    rc, out = go(h, capsys, "ptp", "status", "enp5s0")
    assert rc == 0 and out["detail"] == {"active": True, "outside": False, "role": "MASTER"}
    h.replies[("/usr/bin/systemctl", "is-active", "lynx-ptp4l@enp5s0.service")] = (3, "inactive\n")
    h.replies[("/usr/bin/pgrep", "-a", "-x")] = (0, "77 ptp4l -i eth1 -S\n")
    h.replies[("/usr/sbin/pmc", "-u", "-b")] = (1, "")
    rc, out = go(h, capsys, "ptp", "status", "enp5s0")
    assert out["detail"] == {"active": False, "outside": True, "role": "unknown"}


def test_net_ensure_adds(h, capsys):
    h.replies[("/usr/bin/nmcli", "-g", "GENERAL.CON-UUID")] = (0, UUID + "\n")
    h.replies[("/usr/bin/nmcli", "-g", "ipv4.addresses")] = (0, "172.19.23.5/24\n")
    rc, out = go(h, capsys, "net", "ensure", "enp5s0", "192.168.1.100/24")
    assert rc == 0 and out["ok"]
    assert h.calls[-2:] == [["/usr/bin/nmcli", "con", "mod", "uuid", UUID, "+ipv4.addresses", "192.168.1.100/24"],
                            ["/usr/bin/nmcli", "dev", "reapply", "enp5s0"]]


def test_net_ensure_idempotent(h, capsys):
    h.replies[("/usr/bin/nmcli", "-g", "GENERAL.CON-UUID")] = (0, UUID + "\n")
    h.replies[("/usr/bin/nmcli", "-g", "ipv4.addresses")] = (0, "172.19.23.5/24, 192.168.1.100/24\n")
    rc, out = go(h, capsys, "net", "ensure", "enp5s0", "192.168.1.100/24")
    assert rc == 0 and len(h.calls) == 2  # only the two reads


def test_net_ensure_no_connection(h, capsys):
    h.replies[("/usr/bin/nmcli", "-g", "GENERAL.CON-UUID")] = (0, "\n")
    assert go(h, capsys, "net", "ensure", "enp5s0", "192.168.1.100/24")[0] == 1


def test_sysctl_rmem(h, capsys):
    rc, out = go(h, capsys, "sysctl", "rmem", "16777216")
    assert rc == 0 and out["ok"]
    assert Path(h.SYSCTL_CONF).read_text() == "net.core.rmem_max = 16777216\n"
    assert h.calls == [["/usr/sbin/sysctl", "-w", "net.core.rmem_max=16777216"]]
    assert go(h, capsys, "sysctl", "rmem", str(512 * 1024 * 1024))[0] == 0
    assert go(h, capsys, "sysctl", "rmem", "212992")[0] == 0
    assert h.chowns[0] == (0, 0)


def test_sysctl_wmem(h, capsys):
    rc, out = go(h, capsys, "sysctl", "wmem", "4194304")
    assert rc == 0 and out["ok"] and out["action"] == "sysctl wmem"
    assert Path(h.SYSCTL_CONF).read_text() == "net.core.wmem_max = 4194304\n"
    assert h.calls == [["/usr/sbin/sysctl", "-w", "net.core.wmem_max=4194304"]]
    assert go(h, capsys, "sysctl", "wmem", str(512 * 1024 * 1024))[0] == 0
    assert go(h, capsys, "sysctl", "wmem", "212992")[0] == 0
    assert h.chowns[0] == (0, 0)


def test_sysctl_rmem_and_wmem_share_one_file(h, capsys):
    assert go(h, capsys, "sysctl", "rmem", "134217728")[0] == 0
    assert go(h, capsys, "sysctl", "wmem", "4194304")[0] == 0
    assert Path(h.SYSCTL_CONF).read_text() == "net.core.rmem_max = 134217728\nnet.core.wmem_max = 4194304\n"
    assert go(h, capsys, "sysctl", "rmem", "16777216")[0] == 0  # the other key survives a rewrite
    assert Path(h.SYSCTL_CONF).read_text() == "net.core.rmem_max = 16777216\nnet.core.wmem_max = 4194304\n"
    Path(h.SYSCTL_CONF).write_text("# junk\nvm.swappiness = 1\nnet.core.wmem_max = x\nnet.core.rmem_max = 9\n")
    assert go(h, capsys, "sysctl", "wmem", "4194304")[0] == 0  # only our two keys, only well-formed values, are kept
    assert Path(h.SYSCTL_CONF).read_text() == "net.core.rmem_max = 9\nnet.core.wmem_max = 4194304\n"


def test_sysctl_wmem_umask_failure_and_symlink(h, capsys, tmp_path):
    os.umask(0)
    assert go(h, capsys, "sysctl", "wmem", "4194304")[0] == 0
    os.umask(0o022)
    assert (os.stat(h.SYSCTL_CONF).st_mode & 0o777) == 0o644
    h.replies[("/usr/sbin/sysctl", "-w", "net.core.wmem_max=8388608")] = (255, "")
    rc, out = go(h, capsys, "sysctl", "wmem", "8388608")
    assert rc == 1 and not out["ok"] and Path(h.SYSCTL_CONF).read_text() == "net.core.wmem_max = 4194304\n"
    victim = tmp_path / "victim"
    victim.write_text("keep")
    os.symlink(victim, "%s.%d.tmp" % (h.SYSCTL_CONF, os.getpid()))
    assert go(h, capsys, "sysctl", "wmem", "4194304")[0] == 0
    assert victim.read_text() == "keep" and not os.path.islink(h.SYSCTL_CONF)


def test_good_private_ranges(h, capsys):
    h.replies[("/usr/bin/nmcli", "-g", "GENERAL.CON-UUID")] = (0, UUID + "\n")
    for ip in ("10.1.2.3/8", "172.16.0.5/12", "172.31.0.5/16", "192.168.1.100/24"):
        assert go(h, capsys, "net", "ensure", "enp5s0", ip)[0] == 0


def test_sysctl_umask_and_mode(h, capsys):
    os.umask(0)  # hostile caller umask
    assert go(h, capsys, "sysctl", "rmem", "16777216")[0] == 0
    assert os.umask(0o022) == 0o022  # main reset it
    assert (os.stat(h.SYSCTL_CONF).st_mode & 0o777) == 0o644
    assert not [f for f in os.listdir(os.path.dirname(h.SYSCTL_CONF)) if f.endswith(".tmp")]


def test_sysctl_failure_writes_nothing(h, capsys):
    h.replies[("/usr/sbin/sysctl", "-w", "net.core.rmem_max=16777216")] = (255, "")
    rc, out = go(h, capsys, "sysctl", "rmem", "16777216")
    assert rc == 1 and not out["ok"] and not os.path.exists(h.SYSCTL_CONF)


def test_sysctl_tmp_symlink_not_followed(h, capsys, tmp_path):
    victim = tmp_path / "victim"
    victim.write_text("keep")
    os.symlink(victim, "%s.%d.tmp" % (h.SYSCTL_CONF, os.getpid()))  # attacker-planted
    os.symlink(victim, h.SYSCTL_CONF + ".99999.tmp")  # stale from another pid
    assert go(h, capsys, "sysctl", "rmem", "16777216")[0] == 0
    assert victim.read_text() == "keep"
    assert Path(h.SYSCTL_CONF).read_text() == "net.core.rmem_max = 16777216\n"
    assert not os.path.islink(h.SYSCTL_CONF) and not os.path.exists(h.SYSCTL_CONF + ".99999.tmp")


def test_sysctl_write_error_is_json(h, capsys, monkeypatch):
    monkeypatch.setattr(h, "SYSCTL_CONF", "/nonexistent-dir/x.conf")
    rc, out = go(h, capsys, "sysctl", "rmem", "16777216")
    assert rc == 1 and not out["ok"]


def test_unexpected_exception_is_json(h, capsys, monkeypatch):
    def boom(*a):
        raise RuntimeError("kaboom")
    monkeypatch.setattr(h, "dispatch", boom)
    rc, out = go(h, capsys, "ptp", "status", "enp5s0")
    assert rc == 1 and not out["ok"] and "kaboom" in out["detail"]


def test_pinned_nic(h, capsys):
    pin = Path(h.RIG_NIC_FILE)
    pin.write_text("eth9\n")
    assert go(h, capsys, "ptp", "start", "enp5s0")[0] == 1 and h.calls == []
    pin.write_text("enp5s0\n")
    assert go(h, capsys, "ptp", "start", "enp5s0")[0] == 0
    pin.chmod(0o666)  # writable by others: untrusted
    assert go(h, capsys, "ptp", "start", "enp5s0")[0] == 1
    pin.chmod(0o644)
    h.ROOT_UID = os.getuid() + 1  # not root-owned
    assert go(h, capsys, "ptp", "start", "enp5s0")[0] == 1


def test_static_files():
    root = HELPER.parents[1]
    conf = (root / "linuxptp/lynx-ptp4l.conf").read_text()
    assert "time_stamping\t\tsoftware" in conf and "hardware" not in conf.replace("# ", "").split("time_stamping")[1][:20]
    svc = (root / "systemd/lynx-ptp4l@.service").read_text()
    assert "ExecStart=/usr/sbin/ptp4l -f /etc/linuxptp/lynx-ptp4l.conf -i %i" in svc and "[Install]" not in svc.replace("no [Install]", "")
    for k in ("NoNewPrivileges=yes", "ProtectHome=yes", "ProtectSystem=full",
              "CapabilityBoundingSet=CAP_NET_RAW CAP_NET_BIND_SERVICE CAP_SYS_TIME CAP_NET_ADMIN"):
        assert k in svc.splitlines()
    pkla = (root / "polkit/49-lynx-recorder.pkla").read_text().splitlines()
    for k in ("Identity=unix-group:lynx-recorder", "Action=com.lynxrobotics.recorder.helper",
              "ResultActive=yes", "ResultInactive=yes", "ResultAny=yes"):  # GNOME apps run outside the logind session
        assert k in pkla


@pytest.fixture
def usb(h, monkeypatch, tmp_path):
    base = tmp_path / "usb-serial"
    (base / "ttyUSB0").mkdir(parents=True)
    (base / "ttyUSB0" / "latency_timer").write_text("16\n")
    (base / "ttyUSB1").mkdir()  # not FTDI: no latency_timer
    monkeypatch.setattr(h, "USB_SERIAL", str(base))
    return base


@pytest.mark.parametrize("tty", ["ttyUSB0;id", "ttyACM0", "ttyUSB", "../ttyUSB0", "ttyUSB0\n", "ttyusb0", "ttyUSB1234", "", "-ttyUSB0"])
def test_usb_latency_bad_name(h, capsys, usb, tty):
    rc, out = go(h, capsys, "usb", "latency", tty, "1")
    assert rc == 1 and not out["ok"]
    assert (usb / "ttyUSB0" / "latency_timer").read_text() == "16\n"


@pytest.mark.parametrize("ms", ["0", "17", "-1", "1.5", "01x", " 1", "1\n", "", "100"])
def test_usb_latency_bad_ms(h, capsys, usb, ms):
    rc, out = go(h, capsys, "usb", "latency", "ttyUSB0", ms)
    assert rc == 1 and not out["ok"]
    assert (usb / "ttyUSB0" / "latency_timer").read_text() == "16\n"


def test_usb_latency_needs_the_sysfs_file(h, capsys, usb):
    for tty in ("ttyUSB1", "ttyUSB7"):  # no latency_timer / no such port
        rc, out = go(h, capsys, "usb", "latency", tty, "1")
        assert rc == 1 and "latency_timer" in out["detail"]


def test_usb_latency_writes(h, capsys, usb):
    rc, out = go(h, capsys, "usb", "latency", "ttyUSB0", "1")
    assert (rc, out) == (0, {"ok": True, "action": "usb latency", "detail": 1})
    assert (usb / "ttyUSB0" / "latency_timer").read_text() == "1\n"
    assert h.calls == []  # a sysfs write, no command run


def test_udev_rule():
    rule = (HELPER.parents[1] / "udev/99-lynx-sbg-latency.rules").read_text().splitlines()
    assert 'ACTION=="add", SUBSYSTEM=="usb-serial", DRIVERS=="ftdi_sio", ATTR{latency_timer}="1"' in rule


# ---- serial pin / unpin / list: stable /dev/lynx-<role> names ------------------------------------------------------

SBG_RULE = ('SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", ATTRS{serial}=="AU04YIPF", '
            'SYMLINK+="lynx-sbg", GROUP="dialout", MODE="0660"')


@pytest.fixture
def ser(h, monkeypatch, tmp_path):
    """A fake sysfs: /sys/class/tty/<tty> -> a USB device dir with ids. ttyUSB* sit one level deeper than ttyACM*."""
    dev, cls = tmp_path / "devices", tmp_path / "sys-tty"
    cls.mkdir()
    rules = tmp_path / "70.rules"
    monkeypatch.setattr(h, "SYS_TTY", str(cls))
    monkeypatch.setattr(h, "SERIAL_RULES", str(rules))

    def add(tty, vid, pid, serial):
        usbdev = dev / ("usb-" + tty)
        usbdev.mkdir(parents=True)
        (usbdev / "idVendor").write_text(vid + "\n")
        (usbdev / "idProduct").write_text(pid + "\n")
        if serial is not None:
            (usbdev / "serial").write_text(serial + "\n")
        leaf = usbdev / "1-2:1.0" / tty / "tty" / tty if tty.startswith("ttyUSB") else usbdev / "1-2:1.0" / "tty" / tty
        leaf.mkdir(parents=True)
        (cls / tty).symlink_to(leaf)
    add("ttyUSB0", "0403", "6001", "AU04YIPF")
    add("ttyUSB1", "10c4", "ea60", "0001")
    add("ttyUSB2", "0403", "6001", None)  # adapter without a serial
    add("ttyACM0", "1546", "01a9", "ABC.def_1-2")
    add.rules = rules
    return add


def test_serial_pin_writes_the_rule(h, capsys, ser):
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    assert (rc, out["ok"], out["action"]) == (0, True, "serial pin")
    text = ser.rules.read_text()
    assert SBG_RULE in text.splitlines() and text.startswith("# Written by lynx-rig-helper")
    st = os.stat(ser.rules)
    assert st.st_mode & 0o777 == 0o644 and h.chowns and h.chowns[-1] == (0, 0)
    assert [c[1:] for c in h.calls] == [["control", "--reload"], ["trigger", "--subsystem-match=tty", "--action=add"]]
    assert all(c[0] == "/usr/bin/udevadm" for c in h.calls)
    assert not [p for p in ser.rules.parent.iterdir() if p.name.endswith(".tmp")]
    rc, out = go(h, capsys, "serial", "list")
    assert out["detail"] == {"sbg": {"vendor": "0403", "product": "6001", "serial": "AU04YIPF"}}


def test_serial_pin_acm_and_other_roles_kept(h, capsys, ser):
    go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    go(h, capsys, "serial", "pin", "vectornav", "ttyUSB1")
    go(h, capsys, "serial", "pin", "witmotion", "ttyACM0")
    lines = ser.rules.read_text().splitlines()
    assert SBG_RULE in lines and len([ln for ln in lines if "SYMLINK" in ln]) == 3
    assert any('ATTRS{serial}=="ABC.def_1-2", SYMLINK+="lynx-witmotion"' in ln for ln in lines)


def test_serial_pin_replaces_role_and_device(h, capsys, ser):
    go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    go(h, capsys, "serial", "pin", "imu2", "ttyUSB1")
    go(h, capsys, "serial", "pin", "sbg", "ttyUSB1")  # the role moves to the other device; imu2 loses that device
    d = go(h, capsys, "serial", "list")[1]["detail"]
    assert d == {"sbg": {"vendor": "10c4", "product": "ea60", "serial": "0001"}}
    go(h, capsys, "serial", "pin", "gnss2", "ttyUSB1")  # the device moves to another role: sbg is dropped
    assert list(go(h, capsys, "serial", "list")[1]["detail"]) == ["gnss2"]


def test_serial_pin_unchanged_does_not_reload_udev(h, capsys, ser):
    go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    h.calls.clear()
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    assert rc == 0 and h.calls == []


def test_serial_unpin(h, capsys, ser):
    go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    go(h, capsys, "serial", "pin", "imu2", "ttyUSB1")
    h.calls.clear()
    rc, out = go(h, capsys, "serial", "unpin", "sbg")
    assert rc == 0 and "lynx-sbg" not in ser.rules.read_text() and "lynx-imu2" in ser.rules.read_text()
    assert len(h.calls) == 2
    assert go(h, capsys, "serial", "unpin", "sbg")[0] == 0  # idempotent
    assert go(h, capsys, "serial", "unpin", "nobody")[0] == 1


def test_serial_keeps_foreign_lines(h, capsys, ser):
    ser.rules.write_text('# mine\nKERNEL=="ttyS9", MODE="0666"\n' + SBG_RULE + "\n")
    go(h, capsys, "serial", "pin", "imu2", "ttyUSB1")
    lines = ser.rules.read_text().splitlines()
    assert "# mine" in lines and 'KERNEL=="ttyS9", MODE="0666"' in lines and SBG_RULE in lines


def test_serial_pin_needs_a_serial_number(h, capsys, ser):
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB2")
    assert rc == 1 and "no usable USB serial number" in out["detail"] and "port path is not supported" in out["detail"]
    assert not ser.rules.exists() and h.calls == []


def test_serial_pin_refuses_identical_adapters(h, capsys, ser):
    ser("ttyUSB3", "0403", "6001", "AU04YIPF")  # a clone with the same serial
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    assert rc == 1 and "ttyUSB0, ttyUSB3" in out["detail"] and not ser.rules.exists()


@pytest.mark.parametrize("role", ['sbg"; RUN+="x', "SBG", "sbg ", "sbg\n", "", "nobody", "../sbg", "sbg,", "vectornav2"])
def test_serial_bad_role(h, capsys, ser, role):
    for a in (("pin", role, "ttyUSB0"), ("unpin", role)):
        rc, out = go(h, capsys, "serial", *a)
        assert rc == 1 and not out["ok"]
    assert not ser.rules.exists() and h.calls == []


@pytest.mark.parametrize("tty", ["ttyUSB0;id", "ttyS0", "tty0", "ttyUSB", "../ttyUSB0", "ttyUSB0\n", "ttyusb0", "ttyUSB1234", "", "-ttyUSB0",
                                 "ttyUSB9", "/dev/ttyUSB0", "ttyACM"])
def test_serial_bad_tty(h, capsys, ser, tty):
    rc, out = go(h, capsys, "serial", "pin", "sbg", tty)
    assert rc == 1 and not out["ok"] and not ser.rules.exists() and h.calls == []


@pytest.mark.parametrize("bad", ['AU"04', "a b", "x\nSYMLINK+=\"evil\"", 'a"; RUN+="/bin/sh', "ä", "a" * 65, "AU,04", "x=y", "\\"])
def test_serial_injection_via_usb_serial_is_refused(h, capsys, ser, bad):
    ser("ttyUSB5", "0403", "6001", "placeholder")
    (Path(h.SYS_TTY).resolve().parent / "devices" / "usb-ttyUSB5" / "serial").write_text(bad + "\n")
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB5")
    assert rc == 1 and not ser.rules.exists() and h.calls == []


def test_serial_injection_via_ids_is_refused(h, capsys, ser):
    ser("ttyUSB6", '0403", RUN+="x', "6001", "AU1")
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB6")
    assert rc == 1 and not ser.rules.exists()


def test_rule_line_only_takes_validated_text(h):
    for args in (('sbg"; RUN+="x', "0403", "6001", "A"), ("sbg", "0403", "6001", 'A"'), ("sbg", "04O3", "6001", "A"),
                 ("sbg", "0403", "6001", ""), ("sbg", "0403", "6001", "A\nB"), ("SBG", "0403", "6001", "A")):
        with pytest.raises(h.Bad):
            h.rule_line(*args)
    assert h.rule_line("sbg", "0403", "6001", "AU04YIPF") == SBG_RULE
    assert h.RULE_RE.fullmatch(SBG_RULE)


def test_pin_roles_and_parse_roundtrip(h):
    a, b = ("0403", "6001", "A"), ("10c4", "ea60", "B")
    assert h.pin_roles({"sbg": a, "imu2": b}, "sbg", b) == {"sbg": b}
    assert h.pin_roles({"sbg": a}, "imu2", b) == {"sbg": a, "imu2": b}
    keep, roles = h.parse_rules(h.render_rules(["# x"], {"sbg": a, "imu2": b}))
    assert keep == ["# x"] and roles == {"sbg": a, "imu2": b}


def test_serial_write_failure_leaves_the_old_file(h, capsys, ser, monkeypatch):
    go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    before = ser.rules.read_text()
    monkeypatch.setattr(os, "replace", lambda *a: (_ for _ in ()).throw(OSError("disk full")))
    rc, out = go(h, capsys, "serial", "pin", "imu2", "ttyUSB1")
    assert rc == 1 and ser.rules.read_text() == before
    assert not [p for p in ser.rules.parent.iterdir() if p.name.endswith(".tmp")]


def test_serial_udevadm_failure_is_reported(h, capsys, ser):
    h.replies[("/usr/bin/udevadm", "control", "--reload")] = (1, "")
    rc, out = go(h, capsys, "serial", "pin", "sbg", "ttyUSB0")
    assert rc == 1 and "udevadm failed" in out["detail"] and SBG_RULE in ser.rules.read_text()


def test_serial_usage(h, capsys, ser):
    for a in (["serial"], ["serial", "pin"], ["serial", "pin", "sbg"], ["serial", "pin", "sbg", "ttyUSB0", "x"], ["serial", "list", "x"],
              ["serial", "bogus"], ["serial", "unpin"], ["serial", "unpin", "sbg", "imu2"]):
        assert go(h, capsys, *a)[0] == 1
    assert h.calls == []


def test_serial_list_empty(h, capsys, ser):
    assert go(h, capsys, "serial", "list")[1]["detail"] == {}
