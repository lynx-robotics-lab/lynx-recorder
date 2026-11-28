"""Lucide outline icons, recoloured at load time."""
from pathlib import Path

from PySide6.QtCore import QByteArray, Qt
from PySide6.QtGui import QIcon, QPainter, QPixmap
from PySide6.QtSvg import QSvgRenderer

from .theme import T

DIR = Path(__file__).parent / 'assets' / 'icons'


def icon(name, color=None, size=18, fill=None):
    """Icon `name` drawn in `color` (default: accent ink), optionally filled, at 2x for HiDPI."""
    svg = (DIR / f'{name}.svg').read_text().replace('currentColor', color or T['acc_ink'])
    if fill:
        svg = svg.replace('fill="none"', f'fill="{fill}"', 1)
    pm = QPixmap(size * 2, size * 2)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    QSvgRenderer(QByteArray(svg.encode())).render(p)
    p.end()
    pm.setDevicePixelRatio(2)
    return QIcon(pm)


def swatch(hexc, size=10):
    """Solid colour square, for point-colour legends and menus."""
    pm = QPixmap(size * 2, size * 2)
    pm.fill(hexc)
    pm.setDevicePixelRatio(2)
    return QIcon(pm)


BRAND = Path(__file__).parent / 'assets' / 'lynx-recorder-icon.svg'  # copy of docs/brand/lynx-recorder-icon.svg


def brand_pixmap(size):
    """The Lynx Recorder app icon (lynx head on violet) at `size` px, at 2x for HiDPI."""
    pm = QPixmap(size * 2, size * 2)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    QSvgRenderer(str(BRAND)).render(p)
    p.end()
    pm.setDevicePixelRatio(2)
    return pm


def app_icon():
    """The window / taskbar icon: one pixmap per common size so the shell never scales a small one up."""
    ic = QIcon()
    for n in (16, 24, 32, 48, 64, 128, 256):
        ic.addPixmap(brand_pixmap(n))
    return ic
