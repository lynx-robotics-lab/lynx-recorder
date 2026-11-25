"""Bundled Geist / Geist Mono fonts."""
from pathlib import Path

from PySide6.QtGui import QFontDatabase

SANS, MONO = 'Geist', 'Geist Mono'
DIR = Path(__file__).parent / 'assets' / 'fonts'


def load():
    """Register the bundled fonts with Qt. Call once after QApplication exists."""
    for f in sorted(DIR.glob('*.ttf')):
        QFontDatabase.addApplicationFont(str(f))
