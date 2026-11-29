"""rigpy.StreamWriter: records written from Python read back through rig_rec's reader."""
import pytest
import rigpy


def test_write_read_roundtrip(tmp_path):
    p = tmp_path / 'zed_1_frame.rpk'
    recs = [(1000 + i, 2000 + i, 0, bytes([i]) * i) for i in range(5)]
    with rigpy.StreamWriter(str(p), 6) as w:
        for r in recs:
            w.append(*r)
        w.flush()
        assert w.packets == 5
    assert (w.packets, w.bytes) == (5, p.stat().st_size)  # kept after close
    got = rigpy.read_records(str(p))
    assert got == [(h, s, sy, 6, pay) for h, s, sy, pay in recs]
    with pytest.raises(ValueError, match='closed'):
        w.append(1, 2, 0, b'')
    w.close()  # idempotent


def test_refuses_existing_file_and_big_payload(tmp_path):
    p = tmp_path / 'a.rpk'
    w = rigpy.StreamWriter(str(p), 5)
    with pytest.raises(OSError):
        rigpy.StreamWriter(str(p), 5)
    with pytest.raises(OSError, match='u16'):
        w.append(0, 0, 0, bytes(70000))
    w.close()
    assert rigpy.read_records(str(p)) == []
