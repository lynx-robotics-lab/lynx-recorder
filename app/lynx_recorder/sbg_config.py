"""One-time "Apply & save to device" for the SBG Ellipse: IMU_SHORT 200 Hz and EKF_QUAT 50 Hz, saved to flash, reboot.

Ellipse fw 3.x applies output-rate changes only after a settings save and reboot, so rigd (which never writes flash)
cannot raise the rates itself. This runs only on the user's explicit request, with rigd stopped (it needs the port).
Uses the sbgECom REST-over-serial commands (class 0x10: API_POST 47, API_GET 48), see docs/spikes/2026-11-29-sbgecom.md.
Run: python -m lynx_recorder.sbg_config [/dev/ttyUSB0] [baud]   -> prints one JSON line {"ok":..,"detail":..}
"""
import json
import os
import struct
import sys
import termios
import time

CMD, API_POST, API_GET = 0x10, 47, 48
WANT = {'imuShort': '5ms', 'ekfQuat': '20ms'}  # 200 Hz IMU for gyro time-offset estimation; 50 Hz quaternion for the marker
LOG_ID = {'imuShort': 44, 'ekfQuat': 7}
BAUD = {115200: termios.B115200, 230400: termios.B230400, 460800: termios.B460800, 921600: termios.B921600}


def crc16(b):
    c = 0
    for x in b:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def frame(cls, mid, payload):
    body = bytes((mid, cls)) + struct.pack('<H', len(payload)) + payload
    return b'\xff\x5a' + body + struct.pack('<H', crc16(body)) + b'\x33'


def frames(buf):
    """(frames [(cls, id, payload)], rest of buf)."""
    out, i = [], 0
    while True:
        i = buf.find(b'\xff\x5a', i)
        if i < 0 or i + 6 > len(buf):
            return out, buf[i:] if i >= 0 else b''
        mid, cls, ln = buf[i + 2], buf[i + 3], struct.unpack_from('<H', buf, i + 4)[0]
        end = i + 6 + ln
        if ln > 4086:
            i += 1
            continue
        if end + 3 > len(buf):
            return out, buf[i:]
        if crc16(buf[i + 2:end]) == struct.unpack_from('<H', buf, end)[0] and buf[end + 2] == 0x33:
            out.append((cls, mid, buf[i + 6:end]))
            i = end + 3
        else:
            i += 1


class Port:
    def __init__(self, path, baud):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = BAUD[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buf = b''

    def read(self, secs):
        """All frames arriving within `secs`."""
        got, end = [], time.monotonic() + secs
        while time.monotonic() < end:
            try:
                self.buf += os.read(self.fd, 65536)
            except BlockingIOError:
                time.sleep(0.005)
            f, self.buf = frames(self.buf)
            got += f
        return got

    def ask(self, mid, payload, wait=1.5):
        """(status code, JSON text) of the answer to a REST command, or (None, '') on no answer."""
        os.write(self.fd, frame(CMD, mid, payload))
        end = time.monotonic() + wait
        while time.monotonic() < end:
            for cls, i, p in self.read(0.05):
                if cls == CMD and i == mid and len(p) >= 2:
                    return struct.unpack_from('<H', p)[0], p[2:].rstrip(b'\0').decode(errors='replace')
        return None, ''

    def post(self, path, body=''):
        return self.ask(API_POST, path.encode() + b'\0\0' + body.encode() + b'\0')

    def close(self):
        os.close(self.fd)


def rates(port, secs=3.0):
    n = {}
    for cls, mid, _ in port.read(secs):
        if cls == 0:
            n[mid] = n.get(mid, 0) + 1
    return {k: round(n.get(i, 0) / secs) for k, i in LOG_ID.items()}


def apply_and_save(path='/dev/ttyUSB0', baud=921600, reboot_wait=20.0):
    p = Port(path, baud)
    try:
        before = rates(p, 2.0)
        for msg, rate in WANT.items():
            code, txt = p.post(f'/api/v1/settings/output/comA/messages/{msg}', json.dumps(rate))
            if code != 200:
                return {'ok': False, 'detail': f'setting {msg} to {rate} failed: {code} {txt}'.strip()}
        code, txt = p.post('/api/v1/settings/save')
        if code != 200:
            return {'ok': False, 'detail': f'save to flash failed: {code} {txt}'.strip()}
        p.post('/api/v1/system/reboot')  # it may reboot before answering
        end = time.monotonic() + reboot_wait
        time.sleep(3)
        after = {}
        while time.monotonic() < end:  # back up and streaming at the new rates?
            after = rates(p, 2.0)
            if after['imuShort'] >= 150:
                break
        ok = after.get('imuShort', 0) >= 150 and after.get('ekfQuat', 0) >= 35
        return {'ok': ok, 'before_hz': before, 'after_hz': after,
                'detail': 'saved: IMU 200 Hz, quaternion 50 Hz' if ok else 'saved and rebooted, but the rates did not come up as set'}
    finally:
        p.close()


if __name__ == '__main__':
    a = sys.argv[1:]
    print(json.dumps(apply_and_save(a[0] if a else '/dev/ttyUSB0', int(a[1]) if len(a) > 1 else 921600)))
