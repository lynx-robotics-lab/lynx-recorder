from pathlib import Path

from lynx_recorder.sbg_config import crc16, frame, frames

FIX = Path(__file__).resolve().parents[2] / 'fixtures/sbg/ellipse_d_921600_60s.bin'


def test_crc_check_value():
    assert crc16(b'123456789') == 0x2189


def test_frames_roundtrip_and_split():
    f = frame(0x10, 47, b'/api/v1/settings/save\0\0\0')
    got, rest = frames(b'junk' + f + f[:5])
    assert got == [(0x10, 47, b'/api/v1/settings/save\0\0\0')] and rest == f[:5]


def test_fixture_parses_without_loss():
    got, _ = frames(FIX.read_bytes())
    assert sum(1 for c, i, _ in got if c == 0 and i == 44) == 600  # IMU_SHORT count in the 60 s capture
