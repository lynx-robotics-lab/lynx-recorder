"""ChArUco board: default sizes, validation, detection on the rendered image, exact PDF page size, the dialog."""
import re
from dataclasses import replace

import cv2
import pytest

from lynx_recorder.calib import board as B
from lynx_recorder.calib import screen as S
from lynx_recorder.settings import Settings


@pytest.mark.parametrize('paper', ['A4', 'A3'])
def test_default_fits_and_is_whole_mm(paper):
    s = B.default_spec(paper)
    assert B.validate(s, paper) is None and s.square_mm == int(s.square_mm) and s.marker_mm == round(0.75 * s.square_mm)
    assert B.validate(replace(s, square_mm=s.square_mm + 1, marker_mm=s.marker_mm + 1), paper)  # one mm more no longer fits


def test_render_detects_all_corners():
    s = B.default_spec('A4')
    img = cv2.copyMakeBorder(B.render_png(s, 8), 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    corners, ids, _, _ = cv2.aruco.CharucoDetector(B.to_cv(s)).detectBoard(img)
    assert len(corners) == (s.squares_x - 1) * (s.squares_y - 1)


@pytest.mark.parametrize('paper', ['A4', 'A3'])
def test_pdf_page_size(qapp, tmp_path, paper):
    B.render_pdf(B.default_spec(paper), paper, tmp_path / 'b.pdf')
    data = (tmp_path / 'b.pdf').read_bytes()
    w, h = map(float, re.search(rb'/MediaBox\s*\[\s*0\s+0\s+([\d.]+)\s+([\d.]+)\s*\]', data).groups())
    assert (w, h) == pytest.approx([m / 25.4 * 72 for m in B.PAPERS[paper]], abs=1)


def test_invalid_specs_are_sentences(tmp_path):
    s = B.default_spec('A4')
    assert 'leaves' in B.validate(B.default_spec('A3'), 'A4')
    assert 'smaller than the square' in B.validate(replace(s, marker_mm=s.square_mm), 'A4')
    assert 'needs' in B.validate(replace(s, squares_x=20, squares_y=20, square_mm=5, marker_mm=4, dictionary='DICT_4X4_50'), 'A4')
    assert 'Unknown dictionary' in B.validate(replace(s, dictionary='DICT_NOPE'), 'A4')
    with pytest.raises(ValueError, match='leaves'):
        B.render_pdf(B.default_spec('A3'), 'A4', tmp_path / 'x.pdf')


def test_measured_square_scales_board():
    s = B.default_spec('A4')
    m = replace(s, measured_square_mm=s.square_mm * 1.02)
    assert B.to_cv(s).getSquareLength() == pytest.approx(s.square_mm / 1000)
    assert B.to_cv(m).getSquareLength() == pytest.approx(s.square_mm * 1.02 / 1000)
    assert B.to_cv(m).getMarkerLength() == pytest.approx(s.marker_mm * 1.02 / 1000)
    assert B.width_m(m) == pytest.approx(7 * s.square_mm * 1.02 / 1000) and B.height_m(s) == pytest.approx(5 * s.square_mm / 1000)


def test_dialog_roundtrip(qapp, xdg):
    st = Settings()
    assert st.board == {}
    d = S.BoardDialog(None, st)
    assert d.paper.currentText() == 'A3' and d.save.isEnabled() and not d.preview.pixmap().isNull()
    d.square.setValue(200)
    assert not d.save.isEnabled() and d.err.text()
    d.paper.setCurrentText('A4')
    d.default_b.click()
    assert d.save.isEnabled() and d.spec() == B.default_spec('A4')
    d.measured.setValue(34.5)
    d.save.click()
    assert from_saved(st) == (replace(B.default_spec('A4'), measured_square_mm=34.5), 'A4')


def from_saved(st):
    return B.from_dict(st.board), st.board_paper
