"""System checks for the Sync screen: pure functions over command output, and `probe`, which runs the commands.

Each failed check carries the exact command that fixes it (shown with a Copy button) and, where the root helper can do it,
the helper arguments (`fix`) the Fix button runs. `probe` talks to a PC whose lidars may be off, so every call has a short timeout; run it in a worker.
"""
import json
import os
import re
import subprocess
import tempfile
import urllib.error
import urllib.request
from typing import NamedTuple, Optional

from .system import usb

WANT_RCVBUF = 16 << 20  # what the sensors ask for (SO_RCVBUF, see rig-sensors); the kernel clamps it to rmem_max
FIX_RMEM = 134_217_728  # the value the fix command sets (design.md: raised, 128 MB)
WANT_SNDBUF = 4 << 20  # what rigd asks for on the tap socket (SO_SNDBUF, see rigd tap.rs); the kernel clamps it to wmem_max
FIX_WMEM = 4_194_304
RMEM_PATH = '/proc/sys/net/core/rmem_max'
WMEM_PATH = '/proc/sys/net/core/wmem_max'
RIG_NIC_FILE = '/etc/lynx-recorder/rig-nic'  # optional pin (root-owned, one NIC name); the helper accepts any physical NIC without it


class Check(NamedTuple):
    ok: bool
    text: str
    cmd: Optional[str] = None  # shown with a Copy button when the check fails
    fix: Optional[tuple] = None  # lynx-rig-helper arguments that fix it (the Fix button), when it can


def mb(n):
    return f'{n / (1 << 20):g} MB'


def addresses(ip_json):
    """[(ifname, 'a.b.c.d', prefixlen)] for every IPv4 address in `ip -j addr` output ([] if unparsable)."""
    try:
        ifs = json.loads(ip_json)
    except ValueError:
        return []
    return [(i.get('ifname'), a['local'], a.get('prefixlen')) for i in ifs if isinstance(i, dict)
            for a in i.get('addr_info', []) if a.get('family') == 'inet']


def guess_nic(ip_json, host_ip, ptp_nic=None):
    """The rig NIC: the one holding `host_ip`, else the one ptp4l runs on, else the first non-loopback UP one."""
    held = next((n for n, a, _ in addresses(ip_json) if a == host_ip), None)
    if held or ptp_nic:
        return held or ptp_nic
    try:
        up = [i['ifname'] for i in json.loads(ip_json) if 'UP' in i.get('flags', []) and 'LOOPBACK' not in i.get('flags', [])]
    except (ValueError, TypeError, KeyError):
        up = []
    return up[0] if up else 'enp5s0'


def rig_nic(settings, ip_json=None, ptp_nic=None):
    """The rig NIC: the setting, else `RIG_NIC_FILE`, else the interface holding the host IP."""
    if settings.nic:
        return settings.nic
    try:
        with open(RIG_NIC_FILE) as f:
            nic = f.read().strip()
    except OSError:
        nic = ''
    if nic:
        return nic
    return guess_nic(sh(['ip', '-j', 'addr']) if ip_json is None else ip_json, settings.host_ip, ptp_nic)


def check_address(ip_json, host_ip, nic):
    """The rig address (`host_ip`) is configured on some interface."""
    for n, a, plen in addresses(ip_json):
        if a == host_ip:
            return Check(True, f'Rig address {a}/{plen} on {n}')
    return Check(False, f'Rig address {host_ip} not on any interface', f'sudo ip addr add {host_ip}/24 dev {nic}',
                 ('net', 'ensure', nic, f'{host_ip}/24'))


def parse_pgrep(out):
    """[{'pid', 'nic', 'software'}] from `pgrep -a ptp4l` lines like `378043 ptp4l -i enp5s0 -m -S`."""
    procs = []
    for line in out.splitlines():
        w = line.split()
        if len(w) >= 2 and w[0].isdigit() and w[1].rsplit('/', 1)[-1] == 'ptp4l':
            nic = next((w[i + 1] for i, x in enumerate(w) if x == '-i' and i + 1 < len(w)), None)
            procs.append({'pid': int(w[0]), 'nic': nic, 'software': '-S' in w})
    return procs


def parse_pmc_role(out):
    """'master' / 'slave' from `pmc 'GET PORT_DATA_SET'` output, None when it says nothing usable (no access, no reply)."""
    m = re.search(r'portState\s+(\w+)', out)
    return {'MASTER': 'master', 'GRAND_MASTER': 'master', 'SLAVE': 'slave'}.get(m.group(1)) if m else None


def check_ptp(procs, unit_active, nic):
    """ptp4l runs. 'By the app' means the `lynx-ptp4l@<nic>` unit the app starts through the root helper is active."""
    if not procs:
        return Check(False, 'PTP not running', f'sudo ptp4l -i {nic} -m -S', ('ptp', 'start', nic))
    return Check(True, f"PTP running ({'started by the app' if unit_active else 'started outside the app'})")


def check_rcvbuf(rmem_max, actual):
    """`rmem_max` caps what rigd can get; `actual` is rigd's real SO_RCVBUF (None when rigd is not running)."""
    fix = f'sudo sysctl -w net.core.rmem_max={FIX_RMEM}'
    helper = ('sysctl', 'rmem', str(FIX_RMEM))
    if rmem_max is None:
        return Check(False, 'Receive buffer limit unreadable', f'cat {RMEM_PATH}')
    if rmem_max < WANT_RCVBUF // 2:  # Linux doubles the requested size, so half of it as the cap is enough
        return Check(False, f'Receive buffer limit {mb(rmem_max)}, sensors want {mb(WANT_RCVBUF // 2)}', fix, helper)
    if actual is None:
        return Check(True, f'Receive buffer limit {mb(rmem_max)}')
    if actual < WANT_RCVBUF:  # (rigd logs the same shortfall)
        return Check(False, f'Receive buffer {mb(actual)}, sensors want {mb(WANT_RCVBUF)}', fix, helper)
    return Check(True, f'Receive buffer {mb(actual)}')


def check_sndbuf(wmem_max, actual):
    """The preview tap's send buffer: `wmem_max` caps what rigd can get, `actual` is rigd's real SO_SNDBUF (status `tap_sndbuf`).
    Too small and rigd's tap drops packets whenever the app is busy."""
    fix = f'sudo sysctl -w net.core.wmem_max={FIX_WMEM}'
    helper = ('sysctl', 'wmem', str(FIX_WMEM))
    if wmem_max is None:
        return Check(False, 'Tap send buffer limit unreadable', f'cat {WMEM_PATH}')
    if wmem_max < WANT_SNDBUF // 2:  # Linux doubles the requested size, so half of it as the cap is enough
        return Check(False, f'Tap send buffer limit {mb(wmem_max)}, preview wants {mb(WANT_SNDBUF // 2)}', fix, helper)
    if actual is None:
        return Check(True, f'Tap send buffer limit {mb(wmem_max)}')
    if actual < WANT_SNDBUF:  # rigd started before wmem_max was raised
        return Check(False, f'Tap send buffer {mb(actual)}, preview wants {mb(WANT_SNDBUF)}', fix, helper)
    return Check(True, f'Tap send buffer {mb(actual)}')


def check_lidar(name, ip, reachable, cmd):
    return Check(reachable, f'{name} {ip} ' + ('reachable' if reachable else 'not reachable'), None if reachable else cmd)


def check_serial_latency(scan_result):
    """One check per FTDI-style serial port (the SBG cable): its latency_timer delays each frame by up to that many ms."""
    out = []
    for s in scan_result.serials:
        if s.latency_ms is None:
            continue
        if s.latency_ms <= usb.MAX_LATENCY_MS:
            out.append(Check(True, f'Serial latency {s.latency_ms} ms on {s.tty}'))
        else:
            out.append(Check(False, f'Serial latency {s.latency_ms} ms on {s.tty}: SBG timestamps jitter by up to {s.latency_ms} ms',
                             f'echo {usb.MAX_LATENCY_MS} | sudo tee /sys/bus/usb-serial/devices/{s.tty}/latency_timer',
                             ('usb', 'latency', s.tty, str(usb.MAX_LATENCY_MS))))
    return out


def livox_reachable(livox_status, ping_fn):
    """rigd already hears the Livox (status `connected`), else the ping (only run then)."""
    return bool((livox_status or {}).get('connected')) or bool(ping_fn())


# ---------------------------------------------------------------- running things (short timeouts)
def sh(cmd, timeout=2.0):
    """stdout of `cmd` ('' when it fails, is missing or times out); never raises."""
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
    except (OSError, subprocess.SubprocessError):
        return ''


def ping(ip):
    try:
        return subprocess.run(['ping', '-c1', '-W1', ip], capture_output=True, timeout=2.5).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # a lidar on the rig LAN is never behind $http_proxy


def ptp_role():
    """ptp4l's role through `pmc` (UDS), or None: pmc missing, or the ptp4l socket needs root (the usual case)."""
    with tempfile.TemporaryDirectory() as d:
        return parse_pmc_role(sh(['pmc', '-u', '-b', '0', '-i', os.path.join(d, 'pmc'), '-s', '/var/run/ptp4l', 'GET PORT_DATA_SET'], 1.5))


def http_reachable(ip, timeout=1.0):
    """Any HTTP answer (even an error status) means the sensor is there; refused, unreachable or silent means not."""
    try:
        NO_PROXY.open(f'http://{ip}/', timeout=timeout).close()
    except urllib.error.HTTPError:
        return True
    except (OSError, ValueError):  # URLError, timeouts, refused
        return False
    return True


def read_rmem_max(path=RMEM_PATH):
    try:
        return int(open(path).read())
    except (OSError, ValueError):
        return None


def read_wmem_max(path=WMEM_PATH):
    return read_rmem_max(path)


def usb_scan():
    return usb.scan()


def probe(settings, raw):
    """Run every check. Returns {'checks': [Check x6], 'ptp': {'running', 'nic', 'by_app'}}. `raw` is rigd's status dict."""
    ip_json = sh(['ip', '-j', 'addr'])
    procs = parse_pgrep(sh(['pgrep', '-a', 'ptp4l']))
    nic = rig_nic(settings, ip_json, procs[0]['nic'] if procs else None)
    unit = bool(procs) and sh(['systemctl', 'is-active', f'lynx-ptp4l@{nic}']).strip() == 'active'
    actual = [(raw.get(k) or {}).get('rcvbuf_actual') or None for k in ('hesai', 'livox')]
    actual = min((a for a in actual if a), default=None)
    checks = [
        check_address(ip_json, settings.host_ip, nic),
        check_ptp(procs, unit, nic),
        check_rcvbuf(read_rmem_max(), actual),
        check_sndbuf(read_wmem_max(), raw.get('tap_sndbuf') or None),
        check_lidar('Hesai', settings.hesai_ip, http_reachable(settings.hesai_ip), f'curl -m 1 -I http://{settings.hesai_ip}/'),
        check_lidar('Livox', settings.livox_ip, livox_reachable(raw.get('livox'), lambda: ping(settings.livox_ip)), f'ping -c 3 {settings.livox_ip}'),
        *check_serial_latency(usb_scan()),
    ]
    return {'checks': checks, 'ptp': {'running': bool(procs), 'nic': nic, 'by_app': unit, 'software': bool(procs) and procs[0]['software'],
                                      'role': ptp_role() if procs else None}}
