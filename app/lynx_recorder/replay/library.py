"""Recording library: scans the recordings root in a worker, reading only each folder's `session.json`."""
import json
from datetime import datetime, timedelta
from pathlib import Path

from PySide6.QtCore import QSize, QThreadPool, Signal
from PySide6.QtWidgets import QFileDialog, QLineEdit, QListWidget, QListWidgetItem, QWidget

from ..theme import T
from ..widgets import H, L, V, ibtn
from .player import submit

STREAM_LABELS = {'hesai': 'HESAI', 'livox_points': 'LIVOX', 'livox_imu': 'IMU'}
SYNCED = ('ptp_synced', 'ptp_locked')


def _utc(s):
    return datetime.fromisoformat(s.replace('Z', '+00:00')) if s else None


def _clock(sec):
    sec = int(sec)
    return f'{sec // 3600}:{sec // 60 % 60:02d}:{sec % 60:02d}' if sec >= 3600 else f'{sec // 60:02d}:{sec % 60:02d}'


def sync_badge(meta):
    """(text, colour token) from each sensor's final sync state. Never claims PTP it did not end with."""
    if meta.get('stop_reason') == 'import':
        return 'IMPORTED', 'fg3'
    if not meta.get('ended_utc'):
        return 'UNFINISHED', 'warn'
    states = [((s.get('settings') or {}).get('final_status') or {}).get('sync') or {} for s in meta.get('sensors') or []]
    ok = [isinstance(st, dict) and st.get('state') in SYNCED for st in states]
    if ok and all(ok):
        return 'PTP', 'acc_ink'
    return ('PARTIAL SYNC' if any(ok) else 'NO SYNC'), 'warn'


def describe(folder, now=None):
    """Row data for a session folder, or None if it has no readable `session.json`."""
    try:
        meta = json.loads((Path(folder) / 'session.json').read_text())
    except (OSError, ValueError):
        return None
    try:
        return _describe(folder, meta, now)
    except (ValueError, TypeError, AttributeError):  # one malformed session.json must not empty the whole list
        return None


def _describe(folder, meta, now):
    start, end = _utc(meta.get('created_utc')), _utc(meta.get('ended_utc'))
    now = now or datetime.now().astimezone()
    if start:
        local = start.astimezone(now.tzinfo)
        day = {now.date(): 'TODAY', (now - timedelta(days=1)).date(): 'YESTERDAY'}.get(local.date(),
                                                                                       local.strftime('%d %b %Y').upper())
        date = f"{day} {local.strftime('%H:%M')}"
    else:
        date = '—'
    streams = meta.get('streams') or {}
    size = sum(int(s.get('bytes') or 0) for s in streams.values() if isinstance(s, dict))
    size_s = f'{size / 1e9:.1f} GB' if size >= 1e9 else f'{size / 1e6:.0f} MB'
    badge = sync_badge(meta)
    return {'path': str(folder), 'name': str(meta.get('name') or Path(folder).name), 'date': date,
            'duration': _clock((end - start).total_seconds()) if start and end else '—', 'size': size_s,
            'badge': badge, 'streams': [v for k, v in STREAM_LABELS.items() if k in streams],
            'sort': meta.get('created_utc') or ''}


def scan(root):
    """Rows for every session folder directly under `root`, newest first. Runs in a worker."""
    rows = [describe(d) for d in Path(root).iterdir() if (d / 'session.json').is_file()] if Path(root).is_dir() else []
    return sorted((r for r in rows if r), key=lambda r: r['sort'], reverse=True)


class Library(QWidget):
    """Title with an open-folder button, a search box and the recording list. Emits `openRequested(path)`."""
    openRequested = Signal(str)
    rootChanged = Signal(str)
    _scanned = Signal(object)

    def __init__(self, root):
        super().__init__()
        self.root, self.rows, self.current = root, [], None
        self.busy_lbl = L('', 'status')
        folder = ibtn('folder', 'Open folder')
        folder.clicked.connect(self.pick_folder)
        self.search = QLineEdit()
        self.search.setPlaceholderText('Search recordings')
        self.search.textChanged.connect(self.filter)
        self.list = QListWidget()
        self.list.itemClicked.connect(self._clicked)
        self.empty = L('NO RECORDINGS FOUND', 'meta')
        self.empty.hide()
        lay = V(H(L('Recordings', 'h'), None, self.busy_lbl, folder), self.search, self.list, self.empty, spacing=12,
                margins=(0, 0, 0, 0))
        self.setLayout(lay)
        self._scanned.connect(self._on_scanned)
        self.rescan()

    def _clicked(self, it):
        if it.data(256) != self.current:  # the open recording: keep the operator's place
            self.openRequested.emit(it.data(256))

    def rescan(self, root=None):
        if root and root != self.root:
            self.root = root
            self.rootChanged.emit(root)
        submit(QThreadPool.globalInstance(), self._scanned, self.root, scan, self.root)

    def _on_scanned(self, msg):
        root, rows = msg
        if root != self.root:
            return
        self.rows = [] if isinstance(rows, Exception) else rows
        self.list.clear()
        for r in self.rows:
            it = QListWidgetItem()
            it.setData(256, r['path'])  # Qt.UserRole
            badge, col = r['badge']
            w = QWidget()
            w.setLayout(V(H(L(r['name'], 'h'), None, L(badge, 'meta', color=T[col])),
                          L(f"{r['date']}   ·   {r['duration']}   ·   {r['size']}", 'meta'),
                          L('   ·   '.join(r['streams']) or 'NO STREAMS', 'meta', color=T['fg4']),
                          spacing=4, margins=(16, 12, 14, 12)))
            it.setSizeHint(QSize(280, 80))
            self.list.addItem(it)
            self.list.setItemWidget(it, w)
        self.empty.setVisible(not self.rows)
        self.filter(self.search.text())
        self.select(self.current)

    def filter(self, text):
        text = text.strip().lower()
        for i, r in enumerate(self.rows):
            self.list.item(i).setHidden(bool(text) and text not in r['name'].lower())

    def select(self, path):
        """Mark `path` as the open recording (no signal)."""
        self.current = path
        rows = [i for i, r in enumerate(self.rows) if r['path'] == path]
        self.list.setCurrentRow(rows[0] if rows else -1)  # an outside folder: nothing highlighted

    def set_busy(self, busy):
        self.busy_lbl.setText('OPENING…' if busy else '')
        self.list.setEnabled(not busy)

    def pick_folder(self):
        """A session folder opens it; any other folder becomes the list's root for this run."""
        d = QFileDialog.getExistingDirectory(self, 'Open recording or folder', self.root)
        if d and (Path(d) / 'session.json').is_file():
            self.openRequested.emit(d)
        elif d:
            self.rescan(d)
