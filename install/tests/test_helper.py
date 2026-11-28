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
    for n in ("enp5s0", "lo"):
        (net / n).mkdir(parents=True)
    monkeypatch.setattr(mod, "SYS_NET", str(net))
    monkeypatch.setattr(mod, "SYSCTL_CONF", str(tmp_path / "90.conf"))
    mod.calls = []
    mod.replies = {}

    def fake(argv):
        mod.calls.append(argv)
        return mod.replies.get(tuple(argv[:3]), (0, ""))

    monkeypatch.setattr(mod, "run", fake)
    return mod


def go(h, capsys, *a):
    rc = h.main(list(a))
    return rc, json.loads(capsys.readouterr().out)


@pytest.mark.parametrize("nic", ["enp5s0;rm", "nope", "..", ".", "a" * 16, "$(id)", "enp5s0 x", ""])
def test_bad_nic(h, capsys, nic):
    for args in (("ptp", "start", nic), ("net", "ensure", nic, "192.168.1.100/24")):
        rc, out = go(h, capsys, *args)
        assert rc == 1 and not out["ok"]
    assert h.calls == []


@pytest.mark.parametrize("ip", ["8.8.8.8/24", "192.169.1.1/24", "172.32.0.1/16", "192.168.1.100", "192.168.1.100/33",
                                "192.168.1.100/255.255.255.0", "192.168.1.100/24;id", "192.168.001.100/24", "127.0.0.1/8",
                                "192.168.1.1/31", "::1/64"])
def test_bad_ip(h, capsys, ip):
    rc, out = go(h, capsys, "net", "ensure", "enp5s0", ip)
    assert rc == 1 and not out["ok"] and h.calls == []


@pytest.mark.parametrize("n", ["0", "-1", "536870913", "99999999999", "1e6", "16 ", "abc", ""])
def test_bad_rmem(h, capsys, n):
    rc, out = go(h, capsys, "sysctl", "rmem", n)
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


def test_static_files():
    root = HELPER.parents[1]
    conf = (root / "linuxptp/lynx-ptp4l.conf").read_text()
    assert "time_stamping\t\tsoftware" in conf and "hardware" not in conf.replace("# ", "").split("time_stamping")[1][:20]
    svc = (root / "systemd/lynx-ptp4l@.service").read_text()
    assert "ExecStart=/usr/sbin/ptp4l -f /etc/linuxptp/lynx-ptp4l.conf -i %i" in svc and "[Install]" not in svc.replace("no [Install]", "")
