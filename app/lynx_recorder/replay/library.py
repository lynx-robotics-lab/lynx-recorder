"""Recording library: scans the recordings root in a worker, reading only each folder's `session.json`."""
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path

from PySide6.QtCore import QSize, QThreadPool, Signal
from PySide6.QtWidgets import QFileDialog, QLineEdit, QListWidget, QListWidgetItem, QWidget

from ..theme import T
from ..widgets import H, L, V, ibtn
from .player import ptp_band, submit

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
    # a sensor that recorded nothing (an SBG that was never plugged in) has no timestamps to be unsynced: it does not count
    finals = [(s.get('settings') or {}).get('final_status') or {} for s in meta.get('sensors') or []]
    states = [f.get('sync') or {} for f in finals if f.get('packets') != 0]
    ok = [isinstance(st, dict) and st.get('state') in SYNCED for st in states]
    if ok and all(ok):
        return 'PTP', 'ok'
    return ('PARTIAL SYNC' if any(ok) else 'NO SYNC'), 'warn'


def describe(folder, now=None):
    """Row data for a session folder. A missing, unreadable or malformed `session.json` gives a DAMAGED row named
    after the folder, so the operator sees the recording exists (opening it says why it fails)."""
    try:
        meta = json.loads((Path(folder) / 'session.json').read_text())
        return _describe(folder, meta, now)
    except (OSError, ValueError, TypeError, AttributeError):
        name = Path(folder).name
        return {'path': str(folder), 'name': name, 'date': '—', 'duration': '—', 'size': '—',
                'badge': ('DAMAGED', 'warn'), 'streams': [], 'sort': name}


def _describe(folder, meta, now):
    # UTC, like the folder names and the Replay HUD: one clock for one recording
    start, end = _utc(meta.get('created_utc')), _utc(meta.get('ended_utc'))
    now = (now or datetime.now(timezone.utc)).astimezone(timezone.utc)
    if start:
        start = start.astimezone(timezone.utc)
        day = {now.date(): 'TODAY', (now - timedelta(days=1)).date(): 'YESTERDAY'}.get(start.date(),
                                                                                       start.strftime('%d %b %Y').upper())
        date = f"{day} {start.strftime('%H:%M')} UTC"
    else:
        date = '—'
    streams = meta.get('streams') or {}
    size = sum(int(s.get('bytes') or 0) for s in streams.values() if isinstance(s, dict))
    size_s = f'{size / 1e9:.1f} GB' if size >= 1e9 else f'{size / 1e6:.0f} MB'
    badge = sync_badge(meta)
    if badge[0] == 'PTP' and lock_lost(folder):
        badge = ('PTP (GAPS)', 'warn')
    return {'path': str(folder), 'name': str(meta.get('name') or Path(folder).name), 'date': date,
            'duration': _clock((end - start).total_seconds()) if start and end else '—', 'size': size_s,
            'badge': badge, 'streams': [v for k, v in STREAM_LABELS.items() if k in streams],
            'sort': meta.get('created_utc') or ''}


def lock_lost(folder):
    """Did the Hesai lock band (the timeline's, from `events.jsonl`) drop after it first held?"""
    ev = []
    try:
        with open(Path(folder) / 'events.jsonl') as f:
            for line in f:
                if '"ptp_status"' in line or '"sync_change"' in line:
                    try:
                        ev.append(json.loads(line))
                    except ValueError:  # a line cut short by a crash
                        pass
    except OSError:
        return False
    oks = [ok for _, _, ok in ptp_band([e for e in ev if isinstance(e, dict)], 1 << 63)[0]]
    return True in oks and False in oks[oks.index(True):]


def scan(root):
    """Rows for every session folder directly under `root`, newest first. Runs in a worker."""
    rows = [describe(d) for d in Path(root).iterdir() if (d / 'session.json').is_file()] if Path(root).is_dir() else []
    return sorted(rows, key=lambda r: r['sort'], reverse=True)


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
        # the highlight marks the open recording only: clicks and arrow keys don't move it (select() sets it)
        self.list.setSelectionMode(QListWidget.NoSelection)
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
                          L('   ·   '.join(r['streams']) or 'NO STREAMS', 'meta'),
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
        self.list.clearSelection()  # an outside folder: nothing highlighted
        for i, r in enumerate(self.rows):
            if r['path'] == path:
                sm = self.list.selectionModel()  # item.setSelected() is a no-op under NoSelection
                sm.select(self.list.model().index(i, 0), sm.SelectionFlag.Select)

    def marked(self):
        """Row index of the open recording, or -1."""
        return next((i for i in range(self.list.count()) if self.list.item(i).isSelected()), -1)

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
