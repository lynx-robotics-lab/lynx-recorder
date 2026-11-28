"""ChArUco calibration board: spec, default size per paper, validation, OpenCV board, PNG and exact-size PDF."""
import re
from dataclasses import asdict, dataclass, fields

import cv2
import numpy as np
from PySide6.QtCore import QLineF, QMarginsF, QPointF, QRectF, QSizeF, Qt
from PySide6.QtGui import QFont, QFontMetricsF, QImage, QPageSize, QPainter, QPdfWriter, QPen

PAPERS = {'A4': (297, 210), 'A3': (420, 297)}  # landscape mm
MARGIN_MM = 10
FOOTER_MM = 20  # under the board: the 100 mm check bar and the caption
DPI = 600
BAR_MM = 100
NAMES = sorted(n for n in dir(cv2.aruco) if re.fullmatch(r'DICT_[4-7]X[4-7]_\d+|DICT_ARUCO_ORIGINAL', n))


@dataclass(frozen=True)
class BoardSpec:
    squares_x: int = 7
    squares_y: int = 5
    square_mm: float = 50
    marker_mm: float = 38
    dictionary: str = 'DICT_5X5_100'
    measured_square_mm: float | None = None  # what a ruler says of the printed square; None until measured


def default_spec(paper='A3'):
    """7x5 board, the largest whole-mm square that fits the paper with 10 mm margins and room for the footer."""
    w, h = PAPERS[paper]
    sq = min((w - 2 * MARGIN_MM) // 7, (h - 2 * MARGIN_MM - FOOTER_MM) // 5)
    return BoardSpec(square_mm=sq, marker_mm=round(0.75 * sq))


def from_dict(d):
    """A spec from saved settings; fields that are missing or of the wrong type fall back to the A3 default."""
    base = asdict(default_spec())
    try:
        return BoardSpec(**{k: d[k] for k in base if k in d})
    except TypeError:
        return BoardSpec(**base)


def _dictionary(name):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def validate(spec, paper='A3'):
    """None when the spec can be printed on `paper`, else a sentence saying what is wrong."""
    if spec.squares_x < 2 or spec.squares_y < 2:
        return 'The board needs at least 2 squares in each direction.'
    if spec.square_mm <= 0 or spec.marker_mm <= 0:
        return 'Square and marker sizes must be positive.'
    if spec.marker_mm >= spec.square_mm:
        return f'The marker ({spec.marker_mm:g} mm) must be smaller than the square ({spec.square_mm:g} mm).'
    if spec.measured_square_mm is not None and spec.measured_square_mm <= 0:
        return 'The measured square must be positive, or left empty.'
    if spec.dictionary not in NAMES:
        return f'Unknown dictionary {spec.dictionary}.'
    need, have = spec.squares_x * spec.squares_y // 2, len(_dictionary(spec.dictionary).bytesList)
    if have < need:
        return f'{spec.dictionary} has {have} markers but a {spec.squares_x}x{spec.squares_y} board needs {need}.'
    w, h = PAPERS[paper]
    bw, bh = spec.squares_x * spec.square_mm, spec.squares_y * spec.square_mm
    if bw > w - 2 * MARGIN_MM or bh > h - 2 * MARGIN_MM - FOOTER_MM:
        return (f'The board is {bw:g} x {bh:g} mm but {paper} landscape leaves {w - 2 * MARGIN_MM} x {h - 2 * MARGIN_MM - FOOTER_MM} mm '
                f'({MARGIN_MM} mm margins, {FOOTER_MM} mm for the check bar and caption).')


def _scale(spec):
    return (spec.measured_square_mm or spec.square_mm) / spec.square_mm


def width_m(spec):
    return spec.squares_x * spec.square_mm * _scale(spec) / 1000


def height_m(spec):
    return spec.squares_y * spec.square_mm * _scale(spec) / 1000


def to_cv(spec):
    """The OpenCV board in metres; the printed size is what was measured when that is set."""
    k = _scale(spec) / 1000
    return cv2.aruco.CharucoBoard((spec.squares_x, spec.squares_y), spec.square_mm * k, spec.marker_mm * k, _dictionary(spec.dictionary))


def render_png(spec, px_per_mm, path=None):
    """The nominal board as an 8-bit gray image (no margin); also written to `path` when given."""
    size = (round(spec.squares_x * spec.square_mm * px_per_mm), round(spec.squares_y * spec.square_mm * px_per_mm))
    img = to_cv(BoardSpec(**{**asdict(spec), 'measured_square_mm': None})).generateImage(size, marginSize=0, borderBits=1)
    if path:
        cv2.imwrite(str(path), img)
    return img


def caption(spec):
    return (f'ChArUco {spec.squares_x}×{spec.squares_y} · square {spec.square_mm:g} mm · marker {spec.marker_mm:g} mm · {spec.dictionary}'
            f' · print at 100% (no fit-to-page), then measure the {BAR_MM} mm bar')


def render_pdf(spec, paper, path):
    """One landscape page of exactly `paper`'s size: the board at physical size, a 100 mm bar with mm ticks, a caption."""
    if (err := validate(spec, paper)):
        raise ValueError(err)
    w, h = PAPERS[paper]
    pdf = QPdfWriter(str(path))
    pdf.setPageSize(QPageSize(QSizeF(w, h), QPageSize.Millimeter))
    pdf.setPageMargins(QMarginsF(0, 0, 0, 0))
    pdf.setResolution(DPI)
    mm = DPI / 25.4  # painter coordinates are device pixels
    gray = render_png(spec, 12)  # ~300 dpi; a binary image stays small in the PDF
    img = QImage(gray.data, gray.shape[1], gray.shape[0], gray.strides[0], QImage.Format_Grayscale8)
    bw, bh = spec.squares_x * spec.square_mm, spec.squares_y * spec.square_mm
    top = (h - bh - FOOTER_MM) / 2
    p = QPainter(pdf)
    p.drawImage(QRectF((w - bw) / 2 * mm, top * mm, bw * mm, bh * mm), img)
    y, x0 = (top + bh + 5) * mm, MARGIN_MM * mm
    p.setPen(QPen(Qt.black, 0.15 * mm))
    p.drawLine(QLineF(x0, y, x0 + BAR_MM * mm, y))
    for i in range(BAR_MM + 1):
        p.drawLine(QLineF(x0 + i * mm, y, x0 + i * mm, y + (3 if i % 10 == 0 else 1.5) * mm))
    font = QFont('sans-serif')
    font.setPixelSize(round(2.8 * mm))
    p.setFont(font)
    p.drawText(QPointF(x0 + (BAR_MM + 3) * mm, y + 2 * mm), f'{BAR_MM} mm')
    text = caption(spec)
    room = (w - 2 * MARGIN_MM) * mm
    if (need := QFontMetricsF(font).horizontalAdvance(text)) > room:  # a long caption shrinks to the page width
        font.setPixelSize(int(font.pixelSize() * room / need))
        p.setFont(font)
    p.drawText(QPointF(x0, y + 11 * mm), text)
    p.end()
