import os

import pytest

from lynx_recorder.system import usb


class Sys:
    """A fake /sys under tmp_path: real directories under devices/, symlinks in bus/usb/devices and class/tty."""

    def __init__(self, root):
        self.root = root

    def dev(self, ctrl, hub, chain, **attrs):
        """chain: ['2-1', '2-1.3'] below the root hub; creates the directories and the bus/usb/devices link for the last."""
        d = self.root / 'devices' / 'pci0000:00' / ctrl / hub
        for c in chain:
            d = d / c
        d.mkdir(parents=True, exist_ok=True)
        for k, v in attrs.items():
            (d / k).write_text(f'{v}\n')
        link = self.root / 'bus' / 'usb' / 'devices' / chain[-1]
        link.parent.mkdir(parents=True, exist_ok=True)
        link.symlink_to(os.path.relpath(d, link.parent))
        return d

    def zed(self, ctrl, hub, name, serial, speed=5000):
        return self.dev(ctrl, hub, [name], idVendor='2b03', idProduct='f880', manufacturer='STEREOLABS', product='ZED-2i',
                        serial=serial, speed=speed, busnum=hub[3:], devpath=name.split('-')[1])

    def tty(self, tty, usb_dir, latency=None, driver='ftdi_sio'):
        iface = usb_dir / f'{usb_dir.name}:1.0'
        port = iface / tty  # the usb-serial port device, as real sysfs has it
        port.mkdir(parents=True)
        if latency is not None:
            (port / 'latency_timer').write_text(f'{latency}\n')
        drv = self.root / 'bus' / 'usb-serial' / 'drivers' / driver
        drv.mkdir(parents=True, exist_ok=True)
        (port / 'driver').symlink_to(drv)
        t = self.root / 'class' / 'tty' / tty
        t.mkdir(parents=True)
        (t / 'device').symlink_to(port)


@pytest.fixture
def sysfs(tmp_path):
    return Sys(tmp_path)


def test_empty_sysfs_is_sensible(tmp_path):
    s = usb.scan(str(tmp_path))
    assert s.devices == [] and s.serials == []
    assert usb.zed_units(s.devices) == [] and usb.controller_load(s.devices, {}) == {}
    w = usb.warnings(s)
    assert len(w) == 1 and w[0].startswith('SBG not found')


def test_scan_topology_and_serial(sysfs):
    sysfs.dev('0000:00:14.0', 'usb2', ['usb2'], idVendor='1d6b', idProduct='0003')  # root hub: skipped
    z = sysfs.zed('0000:00:14.0', 'usb2', '2-1', 'ZED123')
    d = sysfs.dev('0000:05:00.3', 'usb1', ['1-2'], idVendor='0403', idProduct='6015', manufacturer='FTDI', product='FT230X',
                  serial='SBG1', speed=12, busnum=1, devpath=2)
    sysfs.tty('ttyUSB0', d, latency=16)
    (sysfs.root / 'class' / 'tty' / 'tty0').mkdir(parents=True)  # not a USB serial port: ignored
    s = usb.scan(str(sysfs.root))
    assert [x.name for x in s.devices] == ['1-2', '2-1']
    zed = s.devices[1]
    assert (zed.vendor, zed.serial, zed.speed, zed.bus, zed.root_hub, zed.controller, zed.devpath) == \
        ('2b03', 'ZED123', 5000.0, 2, 'usb2', '0000:00:14.0', '1')
    assert s.devices[0].controller == '0000:05:00.3' and s.devices[0].speed == 12.0
    assert s.serials == [usb.SerialPort('ttyUSB0', '1-2', 'ftdi_sio', 16)]


def test_acm_port_maps_through_interface(sysfs):
    d = sysfs.dev('0000:00:14.0', 'usb1', ['1-4'], idVendor='1234', idProduct='5678', speed=480)
    iface = d / '1-4:1.0'
    iface.mkdir()
    drv = sysfs.root / 'bus' / 'usb' / 'drivers' / 'cdc_acm'
    drv.mkdir(parents=True)
    (iface / 'driver').symlink_to(drv)
    t = sysfs.root / 'class' / 'tty' / 'ttyACM0'
    t.mkdir(parents=True)
    (t / 'device').symlink_to(iface)  # for CDC-ACM the tty's device is the interface itself
    assert usb.scan(str(sysfs.root)).serials == [usb.SerialPort('ttyACM0', '1-4', 'cdc_acm', None)]


def test_zed_budget_math():
    assert usb.zed_budget_mbps(1280, 720, 30) == pytest.approx(1280 * 2 * 720 * 2 * 30 / 1e6)  # 110.6 MB/s
    assert usb.zed_budget_mbps(1920, 1080, 30) == pytest.approx(248.832)
    assert usb.ZED2I_MODES['HD720'] == (1280, 720, (15, 30, 60))


def test_usb2_zed_warning(sysfs):
    sysfs.zed('0000:00:14.0', 'usb1', '1-3', 'ZEDOLD', speed=480)
    sysfs.tty('ttyUSB0', sysfs.dev('0000:00:14.0', 'usb1', ['1-2'], idVendor='0403', idProduct='6001'), latency=1)
    w = usb.warnings(usb.scan(str(sysfs.root)))
    assert w == [w[0]] and 'ZED ZEDOLD is on a USB 2 link (480 Mb/s)' in w[0]


def test_two_zeds_share_controller_budget(sysfs):
    sysfs.zed('0000:00:14.0', 'usb2', '2-1', 'ZA')
    sysfs.zed('0000:00:14.0', 'usb2', '2-2', 'ZB')
    sysfs.zed('0000:06:00.0', 'usb4', '4-1', 'ZC')  # alone on another controller
    s = usb.scan(str(sysfs.root))
    assert len(usb.zed_units(s.devices)) == 3
    hd1080 = usb.zed_budget_mbps(1920, 1080, 30)
    load = usb.controller_load(s.devices, {'ZA': ('HD1080', 30), 'ZB': ('HD1080', 30), 'ZC': ('HD720', 30)})
    assert load == {'0000:00:14.0': pytest.approx(2 * hd1080), '0000:06:00.0': pytest.approx(110.592)}
    w = [x for x in usb.warnings(s, {'ZA': ('HD1080', 30), 'ZB': ('HD1080', 30)}) if x.startswith('Two ZEDs')]
    assert len(w) == 1 and 'ZA and ZB' in w[0] and '0000:00:14.0' in w[0]
    assert 'about 498 MB/s' in w[0] and 'more than the controller can carry' in w[0]
    ok = [x for x in usb.warnings(s, {'ZA': ('HD720', 30), 'ZB': ('HD720', 30)}) if x.startswith('Two ZEDs')]
    assert 'about 221 MB/s' in ok[0] and 'fits' in ok[0]
    assert 'choose a camera mode' in [x for x in usb.warnings(s) if x.startswith('Two ZEDs')][0]


def test_zed_functions_group_into_one_unit(sysfs):
    # two functions of one camera under a plain hub (same parent and serial); another camera has another serial
    sysfs.dev('0000:00:14.0', 'usb2', ['2-1'], idVendor='2109', idProduct='0820', speed=5000, bDeviceClass='09')
    for n, pid in (('2-1.1', 'f880'), ('2-1.2', 'f881')):
        sysfs.dev('0000:00:14.0', 'usb2', ['2-1', n], idVendor='2b03', idProduct=pid, serial='ZA', speed=5000)
    sysfs.dev('0000:00:14.0', 'usb2', ['2-1', '2-1.3'], idVendor='2b03', idProduct='f880', serial='ZB', speed=5000)
    units = usb.zed_units(usb.scan(str(sysfs.root)).devices)
    assert sorted((u[0].serial, len(u)) for u in units) == [('ZA', 2), ('ZB', 1)]


def test_zed_child_function_joins_parent_unit(sysfs):
    p = sysfs.zed('0000:00:14.0', 'usb2', '2-1', 'ZA')  # the camera's own hub...
    c = p / '2-1.1'
    c.mkdir()
    for k, v in dict(idVendor='2b03', idProduct='f881', speed='480').items():
        (c / k).write_text(v)
    (sysfs.root / 'bus' / 'usb' / 'devices' / '2-1.1').symlink_to(os.path.relpath(c, sysfs.root / 'bus' / 'usb' / 'devices'))
    units = usb.zed_units(usb.scan(str(sysfs.root)).devices)
    assert len(units) == 1 and len(units[0]) == 2
    assert usb.warnings(usb.scan(str(sysfs.root)), {'ZA': ('VGA', 100)}) == [usb.warnings(usb.scan(str(sysfs.root)))[0]]  # no 'two ZEDs'


def test_heavy_neighbour_on_zed_controller(sysfs):
    sysfs.zed('0000:00:14.0', 'usb2', '2-1', 'ZA')
    sysfs.dev('0000:00:14.0', 'usb2', ['2-3'], idVendor='0781', idProduct='5583', product='Ultra Fit', speed=5000, bDeviceClass='00')
    sysfs.dev('0000:00:14.0', 'usb2', ['2-4'], idVendor='046d', idProduct='c52b', product='Receiver', speed=12)  # light: not reported
    sysfs.dev('0000:00:14.0', 'usb2', ['2-5'], idVendor='05e3', idProduct='0610', product='Hub', speed=480, bDeviceClass='09')  # hub: not reported
    w = [x for x in usb.warnings(usb.scan(str(sysfs.root))) if 'shares USB controller' in x]
    assert len(w) == 1 and w[0].startswith('Ultra Fit (2-3)') and 'ZED ZA' in w[0]


def test_serial_latency_warning(sysfs):
    d = sysfs.dev('0000:00:14.0', 'usb1', ['1-2'], idVendor='0403', idProduct='6001', speed=12)
    sysfs.tty('ttyUSB0', d, latency=16)
    w = usb.warnings(usb.scan(str(sysfs.root)))
    assert w == ['Serial latency 16 ms on ttyUSB0: the SBG timestamps will jitter by up to 16 ms; Fix sets it to 1 ms.']


def test_zed2i_video_and_hid_on_companion_buses_are_one_unit(sysfs):
    """This rig's real layout: video 2-1 (USB 3, serial OV0001) on usb2-port1; the camera's internal hub 1-1 on usb1-port1
    (its USB 2 peer) with the HID 1-1.2 (12 Mb/s, the real serial) below it. One camera, on USB 3, no 'two ZEDs'."""
    pci = sysfs.root / 'devices' / 'pci0000:00' / '0000:00:14.0'
    for bus in ('usb1', 'usb2'):
        (pci / bus / f'{bus[3]}-0:1.0' / f'{bus}-port1').mkdir(parents=True)
    (pci / 'usb2/2-0:1.0/usb2-port1/peer').symlink_to('../../../usb1/1-0:1.0/usb1-port1')
    (pci / 'usb1/1-0:1.0/usb1-port1/peer').symlink_to('../../../usb2/2-0:1.0/usb2-port1')
    video = sysfs.dev('0000:00:14.0', 'usb2', ['2-1'], idVendor='2b03', idProduct='f880', serial='OV0001', speed=5000, busnum=2)
    (video / 'port').symlink_to('../2-0:1.0/usb2-port1')
    hub = sysfs.dev('0000:00:14.0', 'usb1', ['1-1'], idVendor='0424', idProduct='2512', speed=480, bDeviceClass='09', busnum=1)
    (hub / 'port').symlink_to('../1-0:1.0/usb1-port1')
    (hub / '1-1:1.0' / '1-1-port2').mkdir(parents=True)
    hid = sysfs.dev('0000:00:14.0', 'usb1', ['1-1', '1-1.2'], idVendor='2b03', idProduct='f881', serial='32957407', speed=12, busnum=1)
    (hid / 'port').symlink_to('../1-1:1.0/1-1-port2')
    s = usb.scan(str(sysfs.root))
    units = usb.zed_units(s.devices)
    assert [[d.name for d in u] for u in units] == [['2-1', '1-1.2']]
    assert usb.unit_serial(units[0]) == '32957407'
    assert usb.controller_load(s.devices, {'32957407': ('HD720', 30)}) == {'0000:00:14.0': pytest.approx(110.592)}
    assert not [w for w in usb.warnings(s, {'32957407': ('HD720', 30)}) if 'ZED' in w]
