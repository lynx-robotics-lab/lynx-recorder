"""USB and serial topology from sysfs, the ZED bandwidth budget, and plain-sentence warnings (design.md section 13, Diagnostics).

Pure functions over a `Scan`; `scan(root)` is the only part that reads files (`root` is `/sys`, or a fake tree in tests).
No root needed. Which USB controller a device hangs off matters because everything on one controller shares its bandwidth.
"""
import os
import re
from typing import NamedTuple, Optional

ZED_VENDOR = '2b03'
# ZED 2i modes: name -> (width, height) of ONE eye, allowed fps. The camera sends both eyes side by side.
ZED2I_MODES = {
    'HD2K': (2208, 1242, (15,)),
    'HD1080': (1920, 1080, (15, 30)),
    'HD720': (1280, 720, (15, 30, 60)),
    'VGA': (672, 376, (15, 30, 60, 100)),
}
USB3_BUDGET_MBPS = 350.0  # approximate: usable MB/s of one USB 3.x controller after protocol overhead (5 Gb/s is ~625 MB/s raw)
USB3_SPEED = 5000  # Mb/s; below this the link is USB 2 (480) or older
MAX_LATENCY_MS = 1  # FTDI latency_timer above this delays small serial reads (GNSS/IMU frames) by up to its value
HIGH_BANDWIDTH_CLASSES = ('08', '0e')  # mass storage, video: the non-ZED devices that can fill a controller at 480 Mb/s
PCI = re.compile(r'^[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-9a-f]$')


class UsbDevice(NamedTuple):
    name: str  # sysfs name, e.g. '2-1.3'
    vendor: str
    product: str
    manufacturer: str
    product_name: str
    serial: str
    speed: Optional[float]  # Mb/s: 1.5, 12, 480, 5000, 10000, 20000
    bus: Optional[int]
    devpath: str
    dev_class: str  # bDeviceClass hex ('09' hub, '00' per interface, ...), '' if unknown
    root_hub: Optional[str]  # 'usb2'
    controller: Optional[str]  # PCI address of the host controller, '0000:05:00.3'
    path: str  # resolved sysfs directory


class SerialPort(NamedTuple):
    tty: str  # 'ttyUSB0'
    usb: Optional[str]  # `UsbDevice.name` it belongs to
    driver: str  # 'ftdi_sio', 'cdc_acm', ...
    latency_ms: Optional[int]  # FTDI latency_timer when the driver exposes it


class Scan(NamedTuple):
    devices: list  # UsbDevice, root hubs excluded
    serials: list  # SerialPort


def _read(*parts):
    try:
        with open(os.path.join(*parts), errors='replace') as f:
            return f.read().strip()
    except OSError:
        return ''


def _num(s, kind=float):
    try:
        return kind(s)
    except ValueError:
        return None


def _topology(real):
    """(root hub, controller PCI address) from a resolved path like .../0000:00:14.0/usb2/2-1."""
    parts = real.split(os.sep)
    for i, p in enumerate(parts):
        if re.fullmatch(r'usb\d+', p):
            pci = parts[i - 1] if i and PCI.match(parts[i - 1]) else None
            return p, pci
    return None, None


def _driver(path):
    link = os.path.join(path, 'driver')
    return os.path.basename(os.path.realpath(link)) if os.path.islink(link) else ''


def scan(root='/sys'):
    """Every non-hub-root USB device under `<root>/bus/usb/devices`, and the tty serial ports mapped back to them."""
    base = os.path.join(root, 'bus', 'usb', 'devices')
    devices = []
    for name in sorted(os.listdir(base)) if os.path.isdir(base) else []:
        d = os.path.join(base, name)
        vendor = _read(d, 'idVendor')
        if not vendor or re.fullmatch(r'usb\d+', name):  # interfaces ('2-1:1.0') have no idVendor; usbN are root hubs
            continue
        real = os.path.realpath(d)
        hub, pci = _topology(real)
        devices.append(UsbDevice(
            name, vendor, _read(d, 'idProduct'), _read(d, 'manufacturer'), _read(d, 'product'), _read(d, 'serial'),
            _num(_read(d, 'speed')), _num(_read(d, 'busnum'), int), _read(d, 'devpath'),
            _read(d, 'bDeviceClass').lower(), hub, pci, real))
    by_path = {d.path: d for d in devices}
    serials = []
    tty_dir = os.path.join(root, 'class', 'tty')
    for tty in sorted(os.listdir(tty_dir)) if os.path.isdir(tty_dir) else []:
        if not re.fullmatch(r'tty(USB|ACM)\d+', tty):
            continue
        dev = os.path.join(tty_dir, tty, 'device')
        if not os.path.exists(dev):
            continue
        p, drv, owner = os.path.realpath(dev), '', None
        while p and p != os.sep and owner is None:  # up from the tty's device (a port or an interface) to the USB device
            drv = drv or _driver(p)
            owner = by_path.get(p)
            p = os.path.dirname(p)
        lat = _read(dev, 'latency_timer') or _read(root, 'bus', 'usb-serial', 'devices', tty, 'latency_timer')
        serials.append(SerialPort(tty, owner.name if owner else None, drv, _num(lat, int)))
    return Scan(devices, serials)


def zed_budget_mbps(width, height, fps):
    """MB/s a ZED needs: both eyes side by side (2 * width), 2 bytes per pixel (YUYV), `fps` frames a second. `width`/`height` are per eye."""
    return width * 2 * height * 2 * fps / 1e6


def _mode_mbps(mode_fps):
    mode, fps = mode_fps
    w, h, _ = ZED2I_MODES[mode]
    return zed_budget_mbps(w, h, fps)


def zed_units(devices):
    """[[UsbDevice]]: ZED devices grouped per physical camera (a ZED 2i shows a video device and an MCU/HID device).

    One group when a ZED sits below another ZED device (its own internal hub); else devices under the same hub/port
    parent with the same serial; else each alone. ponytail: not verified on real hardware (no ZED was plugged in).
    """
    zeds = [d for d in devices if d.vendor == ZED_VENDOR]
    paths = {d.path for d in zeds}

    def key(d):
        up, top = d.path, None
        while len(up) > 1:  # the topmost ZED among this device and its ancestors
            if up in paths:
                top = up
            up = os.path.dirname(up)
        if top != d.path or any(p.startswith(d.path + os.sep) for p in paths):
            return top  # in a ZED's own hub tree
        return (os.path.dirname(d.path), d.serial) if d.serial else d.path

    units = {}
    for d in zeds:
        units.setdefault(key(d), []).append(d)
    return list(units.values())


def _unit_serial(unit):
    return next((d.serial for d in unit if d.serial), '')


def _label(unit):
    return _unit_serial(unit) or f'on port {unit[0].name}'


def _unit_mbps(unit, cam_modes):
    m = next((cam_modes[d.serial] for d in unit if d.serial in cam_modes), None)
    return _mode_mbps(m) if m else 0.0


def controller_load(devices, cam_modes):
    """{controller PCI address: MB/s} the ZEDs on it need at the chosen (mode, fps) per serial (`cam_modes`)."""
    load = {}
    for u in zed_units(devices):
        load[u[0].controller] = load.get(u[0].controller, 0.0) + _unit_mbps(u, cam_modes)
    return load


def neighbours(devices, dev):
    """Other devices on the same controller (they share its bandwidth)."""
    return [d for d in devices if d is not dev and d.controller == dev.controller and dev.controller]


def _heavy(d):
    return d.dev_class != '09' and ((d.speed or 0) >= USB3_SPEED or d.dev_class in HIGH_BANDWIDTH_CLASSES)


def warnings(scan_result, cam_modes=None):
    """Plain sentences about problems found; [] when nothing is wrong."""
    cam_modes = cam_modes or {}
    out = []
    units = zed_units(scan_result.devices)
    for u in units:
        speed = max(d.speed or 0 for d in u)
        if speed < USB3_SPEED:
            out.append(f'ZED {_label(u)} is on a USB 2 link ({speed:g} Mb/s): use a USB 3 port and the USB 3 cable that came with it, '
                       'and plug it straight into the PC, not through a hub.')
    by_ctrl = {}
    for u in units:
        by_ctrl.setdefault(u[0].controller, []).append(u)
    for ctrl, us in by_ctrl.items():
        if ctrl is None:  # topology unknown: cannot say who shares what
            continue
        load = sum(_unit_mbps(u, cam_modes) for u in us)
        if len(us) > 1:
            names = ' and '.join(_label(u) for u in us)
            need = (f'together they need about {load:.0f} MB/s of about {USB3_BUDGET_MBPS:.0f} MB/s usable' +
                    (', which is more than the controller can carry' if load > USB3_BUDGET_MBPS else ', which fits')
                    if load else 'choose a camera mode to see the bandwidth they need')
            out.append(f'Two ZEDs ({names}) share USB controller {ctrl}: {need}. '
                       'Plug one into a port served by a different controller.')
        zed = us[0][0]
        heavy = [d for d in neighbours(scan_result.devices, zed) if d.vendor != ZED_VENDOR and _heavy(d)]
        for d in heavy:
            out.append(f'{d.product_name or d.vendor + ":" + d.product} ({d.name}) shares USB controller {ctrl} with ZED '
                       f'{_label(us[0])} and can use much of its bandwidth: move it to another controller.')
    for s in scan_result.serials:
        if s.latency_ms is not None and s.latency_ms > MAX_LATENCY_MS:
            out.append(f'Serial latency {s.latency_ms} ms on {s.tty}: the SBG timestamps will jitter by up to '
                       f'{s.latency_ms} ms; Fix sets it to {MAX_LATENCY_MS} ms.')
    if not scan_result.serials:
        out.append('SBG not found: no USB serial adapter (ttyUSB or ttyACM) is present; check its cable and power.')
    return out
