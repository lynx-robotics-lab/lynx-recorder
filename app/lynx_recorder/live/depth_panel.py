"""A Cameras cell's DEPTH SETTINGS side panel, like ZED Depth Viewer's: presets, depth mode, confidence, fill, range and
stabilization (sent to lynx-zed), the colour range and point-cloud options (drawn here), the measure tool and snapshots.
Every edit calls `cell.edit(**changes)`; the cell saves the settings per camera and sends them on the next heartbeat."""
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QButtonGroup, QCheckBox, QComboBox, QFrame, QGridLayout, QPushButton, QScrollArea, QSlider,
                               QVBoxLayout, QWidget)

from ..display_panel import flag, spin
from ..widgets import H, L, div, toggles
from ..zed import depth as D

PRESET_NAMES = (('fast', 'FAST'), ('balanced', 'BALANCED'), ('dense', 'DENSE'))
DENSITY_NAMES = ('FULL', '1/2', '1/4')


def slider(cb, tracking=True):
    s = QSlider(Qt.Horizontal)
    s.setRange(0, 100)
    s.setTracking(tracking)  # False: only on release (settings that re-open the camera)
    s.valueChanged.connect(cb)
    return s


def button(text, tip, cb):
    b = QPushButton(text)
    b.setObjectName('mt')
    b.setToolTip(tip)
    b.clicked.connect(lambda _=False: cb())
    return b


class DepthPanel(QScrollArea):
    WIDTH = 272

    def __init__(self, cell):
        super().__init__()
        self.cell = cell
        self.setObjectName('depthpanel')
        self.setFixedWidth(self.WIDTH)
        self.setWidgetResizable(True)
        self.setFrameShape(QFrame.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        body = QWidget()
        body.setObjectName('depthpanel')
        v = QVBoxLayout(body)
        v.setContentsMargins(14, 10, 12, 14)
        v.setSpacing(6)
        ed = cell.edit

        tips = {'fast': 'NEURAL LIGHT, SDK confidence, no fill: the lightest neural depth',
                'balanced': 'NEURAL, SDK confidence, no fill',
                'dense': 'NEURAL PLUS (or the best mode that opens), confidence 100, fill holes: the most pixels, some estimated'}
        self.presets = QWidget()  # the presets, each with the valid depth last seen with it underneath
        g = QGridLayout(self.presets)
        g.setContentsMargins(0, 0, 0, 0)
        g.setSpacing(0)
        g.setColumnStretch(3, 1)
        self.presets.group = QButtonGroup(self.presets)
        self.presets.group.setExclusive(False)  # none checked when the settings match no preset
        self.valid_labels = {}
        for i, (k, t) in enumerate(PRESET_NAMES):
            b = QPushButton(t)
            b.setObjectName('mt')
            b.setCheckable(True)
            b.setToolTip(tips[k])
            self.presets.group.addButton(b, i)
            g.addWidget(b, 0, i)
            lab = self.valid_labels[k] = L('', 'meta')
            lab.setToolTip('Valid depth (pixels with a depth / all pixels) last seen with this preset on this camera')
            g.addWidget(lab, 1, i)
        self.presets.group.idClicked.connect(lambda i: cell.apply_preset(PRESET_NAMES[i][0]))
        reset = button('RESET TO DEFAULTS', 'NEURAL LIGHT, the SDK\'s confidence (95 / 100), no fill, full range', cell.reset_depth)

        self.mode = QComboBox()
        for m in D.MODES:
            self.mode.addItem(D.MODE_LABELS[m], m)
        self.mode.setToolTip('Depth algorithm. Changing it re-opens the camera (about 2 s of preview)')
        self.mode.activated.connect(lambda i: ed(mode=self.mode.itemData(i)))
        self.conf = slider(lambda x: ed(confidence=x))
        self.conf.setToolTip('Confidence threshold: 100 keeps every pixel the SDK computed; lower drops the uncertain ones '
                             '(edges, plain surfaces). Applied live')
        self.tconf = slider(lambda x: ed(texture_confidence=x))
        self.tconf.setToolTip('Texture confidence threshold: 100 keeps every pixel; lower drops pixels in low-texture areas. '
                              'Applied live')
        self.conf_v, self.tconf_v = L('', 'metaw'), L('', 'metaw')
        self.fill = QCheckBox('Fill holes (estimated depth,\nnot measured)')
        self.fill.setToolTip('SDK fill mode: every pixel gets a depth, holes are interpolated. Applied live')
        self.fill.toggled.connect(lambda on: ed(fill=on))
        self.min = spin(0, 20, 0.1, ' m', lambda x: ed(min_m=x), 2)
        self.max = spin(0, 40, 0.5, ' m', lambda x: ed(max_m=x), 1)
        for sp, tip in ((self.min, 'Nearest depth computed'), (self.max, 'Farthest depth computed')):
            sp.setSpecialValueText('SDK')
            sp.setFixedWidth(74)
            sp.setToolTip(f'{tip}; SDK = the SDK\'s own limit. Re-opens the camera')
        self.stab = slider(lambda x: ed(stabilization=x), tracking=False)
        self.stab.setToolTip('Depth stabilization: temporal smoothing of static scenes (0 = off). Re-opens the camera on release')
        self.stab_v = L('', 'metaw')
        self.stab.sliderMoved.connect(lambda x: self.stab_v.setText(str(x)))

        self.cauto = flag('AUTO', 'Colour scale from the 2nd to the 98th percentile of the depth', lambda on: ed(cmap_auto=on))
        self.clo = spin(0, 100, 0.5, ' m', lambda x: ed(cmap_min=x), 1)
        self.chi = spin(0.1, 100, 0.5, ' m', lambda x: ed(cmap_max=x), 1)
        for sp in (self.clo, self.chi):
            sp.setFixedWidth(64)
        self.colour = toggles(['RGB', 'DEPTH', 'HEIGHT'], 0, lambda i: ed(cloud_colour=D.CLOUD_COLOURS[i]))
        self.size = spin(1, 10, 0.5, ' px', lambda x: ed(point_size=x))
        self.size.setFixedWidth(64)
        self.density = toggles(list(DENSITY_NAMES), 0, lambda i: ed(density=D.DENSITY[i]))
        self.density.setToolTip('Cloud decimation: every pixel, every 2nd or every 4th (each way); at most 200 k points')

        self.measure = flag('MEASURE', 'Click a point on the image or depth for its depth and XYZ; click a second for the '
                            '3D distance between them', cell.set_measure)
        clear = button('CLEAR', 'Remove the measured points', cell.clear_measure)
        self.save_cloud = QPushButton('SAVE CLOUD .PLY')
        self.save_depth = QPushButton('SAVE DEPTH .PNG + .NPY')
        for b, kind, tip in ((self.save_cloud, 'ply', 'The point cloud at the camera\'s full resolution, coloured by the image'),
                             (self.save_depth, 'depth', '16-bit PNG in mm and float32 .npy in metres, full resolution')):
            b.setObjectName('mt')
            b.setToolTip(f'{tip}, to snapshots/ in the recordings folder')
            b.clicked.connect(lambda _=False, k=kind: cell.save_snapshot(k))
        self.saved = L('', 'meta', wrap=True)

        cap = lambda t: L(t, 'meta')
        valued = lambda t, val: H(cap(t), None, val, spacing=4)
        v.addLayout(H(L('DEPTH SETTINGS', 'h'), None, button('×', 'Close', cell.toggle_panel), spacing=4))
        left = lambda *w: H(*w, None, spacing=0)
        for item in (cap('PRESET  ·  VALID DEPTH LAST SEEN'), self.presets, left(reset), div(),
                     cap('DEPTH MODE'), self.mode, L('re-opens the camera', 'meta'),
                     valued('CONFIDENCE', self.conf_v), self.conf, valued('TEXTURE CONFIDENCE', self.tconf_v), self.tconf,
                     self.fill, cap('RANGE  (re-opens)'), H(L('MIN', 'meta'), self.min, L('MAX', 'meta'), self.max, None, spacing=6),
                     valued('STABILIZATION  (re-opens)', self.stab_v), self.stab, div(),
                     cap('COLOUR RANGE'), H(self.cauto, self.clo, self.chi, None, spacing=6), div(),
                     cap('POINT CLOUD'), self.colour, H(L('POINT SIZE', 'meta'), self.size, None, spacing=6),
                     H(L('DENSITY', 'meta'), self.density, spacing=6), div(),
                     left(self.measure, clear), left(self.save_cloud), left(self.save_depth), self.saved):
            (v.addLayout if not isinstance(item, QWidget) else v.addWidget)(item)
        v.addStretch(1)
        self.setWidget(body)

    def sync(self, s):
        """Show settings `s` without echoing edits back."""
        ws = (self.mode, self.conf, self.tconf, self.fill, self.min, self.max, self.stab, self.cauto, self.clo, self.chi,
              self.size, self.colour.group, self.density.group, self.presets.group)
        for w in ws:
            w.blockSignals(True)
        self.mode.setCurrentIndex(D.MODES.index(s['mode']))
        self.conf.setValue(s['confidence'])
        self.tconf.setValue(s['texture_confidence'])
        self.conf_v.setText(str(s['confidence']))
        self.tconf_v.setText(str(s['texture_confidence']))
        self.fill.setChecked(s['fill'])
        self.min.setValue(s['min_m'])
        self.max.setValue(s['max_m'])
        self.stab.setValue(s['stabilization'])
        self.stab_v.setText(str(s['stabilization']))
        self.cauto.setChecked(s['cmap_auto'])
        self.clo.setValue(s['cmap_min'])
        self.chi.setValue(s['cmap_max'])
        self.clo.setEnabled(not s['cmap_auto'])
        self.chi.setEnabled(not s['cmap_auto'])
        self.size.setValue(s['point_size'])
        self.colour.group.button(D.CLOUD_COLOURS.index(s['cloud_colour'])).setChecked(True)
        self.density.group.button(D.DENSITY.index(s['density'])).setChecked(True)
        for i, (k, _) in enumerate(PRESET_NAMES):
            self.presets.group.button(i).setChecked(D.matches(k, s))
        for w in ws:
            w.blockSignals(False)

    def set_valid(self, seen):
        """`seen`: preset name -> valid fraction last seen with it."""
        for k, lab in self.valid_labels.items():
            lab.setText(f'{seen[k] * 100:.0f} %' if k in seen else '—')

    def set_depth_live(self, on):
        """Snapshots need depth running."""
        for b in (self.save_cloud, self.save_depth):
            b.setEnabled(on)
