"""Design tokens and the app stylesheet, lifted verbatim from docs/ui-spec/preview2.py.

`T` is the live token dict for the current mode; `use()` refills it in place, so modules that
imported `T` always see the current mode. Point colours (`hes`, `liv`) are per mode and can be
overridden by the user; overrides live in Settings.

Status has its own tokens: `ok` (locked, live, passed), `warn` (unknown, needs attention) and `rec` (failed,
dropping, recording). The violet accent is for selection and focus only, never for a state.
"""
from PySide6.QtGui import QColor

from .fonts import MONO, SANS

MODES = {
    'Black': dict(void='#000000', chrome='#191919', raised='#2d2d2d', line='#2d2d2d', edge='#4a4a4a',
                  fg='#ffffff', fg2='#c8c8c8', fg3='#9e9e9e', fg4='#646464',
                  acc_fill='#c6aaff', acc_ink='#c6aaff', acc_line='#c6aaff', on_acc='#000000',
                  rec='#ff3b30', warn='#ffb020', ok='#5fd68f', rec_fill='#d92a20', hes=(236, 236, 236), liv=(198, 170, 255), grid=(34, 34, 34),
                  axes=('#ffffff', '#c6aaff', '#7a7a7a')),
    'White': dict(void='#ffffff', chrome='#efefef', raised='#e2e2e2', line='#dadada', edge='#b8b8b8',
                  fg='#000000', fg2='#2b2b2b', fg3='#595959', fg4='#8a8a8a',
                  acc_fill='#c6aaff', acc_ink='#7c5cff', acc_line='#7c5cff', on_acc='#000000',
                  rec='#d0211a', warn='#9a5c00', ok='#127a45', rec_fill='#d0211a', hes=(24, 24, 24), liv=(124, 92, 255), grid=(232, 232, 232),
                  axes=('#000000', '#7c5cff', '#9a9a9a')),
}
POINT_KEYS = ('hes', 'liv')
# point-colour swatches per mode (each readable on that mode's viewport background)
SWATCHES = {'Black': [('White', '#ececec'), ('Silver', '#8f8f8f'), ('Lavender', '#c6aaff'), ('Ice', '#7fe3ff'),
                      ('Mint', '#7ff2c0'), ('Sand', '#ffd08a'), ('Coral', '#ff8f7a'), ('Rose', '#ff9ad5')],
            'White': [('Black', '#181818'), ('Graphite', '#6b6b6b'), ('Violet', '#7c5cff'), ('Teal', '#00839e'),
                      ('Green', '#1a8f5a'), ('Ochre', '#a86b00'), ('Brick', '#c2412d'), ('Magenta', '#c2338f')]}

T = dict(MODES['Black'])
T['mode'] = 'Black'


def to_hex(rgb):
    return '#%02x%02x%02x' % tuple(rgb)


def to_rgb(hexc):
    return tuple(int(hexc[k:k + 2], 16) for k in (1, 3, 5))


def use(mode, settings=None):
    """Make `mode` current: refill `T` from MODES plus the user's saved point colours for that mode."""
    T.clear()
    T.update(MODES[mode], mode=mode)
    if settings is not None:
        for key in POINT_KEYS:
            c = QColor(settings.point_color(mode, key) or '')
            if c.isValid():  # a corrupt ini value falls back to the theme default instead of crashing
                T[key] = (c.red(), c.green(), c.blue())
    return T


def qss(t=T):
    return f"""
* {{ font-family: '{SANS}'; font-size: 13px; color: {t['fg']}; }}
#root, #chrome {{ background: {t['chrome']}; }}
#header {{ background: {t['void']}; }}
#footer {{ background: {t['void']}; }}
#tabs {{ background: {t['chrome']}; border-bottom: 1px solid {t['line']}; }}
QPushButton#tab {{ background: transparent; border: none; border-bottom: 2px solid transparent; color: {t['fg3']};
                  padding: 11px 2px 9px 2px; margin-right: 22px; font-size: 13px; font-weight: 500; }}
QPushButton#tab:hover {{ color: {t['fg']}; }}
QPushButton#tab:checked {{ color: {t['fg']}; border-bottom: 2px solid {t['acc_line']}; }}
QLabel#word {{ font-size: 19px; font-weight: 600; letter-spacing: -0.3px; }}
QLabel#status {{ font-family: '{MONO}'; font-size: 11px; color: {t['acc_ink']}; letter-spacing: 1.2px; }}
QLabel#badge {{ font-family: '{MONO}'; font-size: 11px; font-weight: 600; letter-spacing: 1.2px; color: {t['fg3']};
                border: 1px solid {t['edge']}; border-radius: 3px; padding: 4px 10px; }}
QLabel#note {{ font-size: 12px; color: {t['fg2']}; }}
QLabel#stateL {{ font-size: 30px; font-weight: 600; letter-spacing: -0.4px; }}
QLabel#meta {{ font-family: '{MONO}'; font-size: 11px; color: {t['fg3']}; letter-spacing: .6px; }}
QLabel#metaw {{ font-family: '{MONO}'; font-size: 11px; color: {t['fg2']}; letter-spacing: .6px; }}
QLabel#h {{ font-size: 14px; font-weight: 600; }}
QLabel#body {{ color: {t['fg2']}; }}
QLabel#num {{ font-family: '{MONO}'; font-size: 24px; }}
QLabel#numL {{ font-family: '{MONO}'; font-size: 44px; letter-spacing: -1px; }}
QLabel#numXL {{ font-family: '{MONO}'; font-size: 76px; letter-spacing: -3px; }}
QFrame#div {{ background: {t['line']}; max-height: 1px; min-height: 1px; }}
QFrame#vdiv {{ background: {t['line']}; max-width: 1px; min-width: 1px; }}
QFrame#tile {{ background: {t['void']}; border: 1px solid {t['line']}; }}
QPushButton {{ background: transparent; border: 1px solid {t['edge']}; border-radius: 3px; padding: 7px 14px; font-weight: 500; }}
QPushButton:hover {{ border-color: {t['fg2']}; }}
QPushButton:disabled {{ color: {t['fg4']}; border-color: {t['line']}; }}
QPushButton#primary {{ background: {t['acc_fill']}; color: {t['on_acc']}; border: 1px solid {t['acc_fill']}; font-weight: 600; }}
QPushButton#primary:disabled {{ background: transparent; color: {t['fg4']}; border-color: {t['line']}; }}
QPushButton#rec {{ background: {t['rec_fill']}; color: #ffffff; border: 1px solid {t['rec_fill']}; border-radius: 3px; padding: 13px;
                  font-size: 14px; font-weight: 600; }}
QPushButton#rec:hover {{ border-color: {t['fg']}; }}
QPushButton#rec[state="unsynced"] {{ background: {t['void']}; color: {t['warn']}; border-color: {t['warn']}; }}
QPushButton#rec[state="stop"] {{ background: {t['void']}; color: {t['fg']}; border-color: {t['rec']}; }}
QPushButton#rec:disabled {{ background: transparent; color: {t['fg4']}; border-color: {t['line']}; }}
QPushButton#outline {{ padding: 7px 14px; }}
QPushButton#ib {{ background: transparent; border: none; padding: 3px; }}
QPushButton#mt {{ background: transparent; border: none; border-bottom: 1px solid transparent; border-radius: 0; color: {t['fg3']};
                 font-family: '{MONO}'; font-size: 11px; letter-spacing: 1px; padding: 3px 0; margin-right: 14px; }}
QPushButton#mt:hover {{ color: {t['fg']}; }}
QPushButton#mt:checked {{ color: {t['fg']}; border-bottom: 1px solid {t['acc_line']}; }}
QPushButton#mt:disabled {{ color: {t['fg4']}; }}
QPushButton#themeswitch {{ background: transparent; border: none; padding: 0; }}
QPushButton#fb {{ background: transparent; border: none; border-radius: 2px; padding: 4px 8px; font-family: '{MONO}'; font-size: 11px;
                 letter-spacing: .8px; color: {t['fg3']}; }}
QPushButton#fb:hover {{ color: {t['fg']}; background: {t['raised']}; }}
QPushButton#fb:disabled {{ color: {t['fg4']}; background: transparent; }}
QPushButton#fb[rec="true"] {{ color: {t['rec']}; }}
QCheckBox {{ color: {t['fg2']}; spacing: 9px; }}
QCheckBox:disabled {{ color: {t['fg4']}; }}
QCheckBox::indicator {{ width: 14px; height: 14px; border: 1px solid {t['edge']}; border-radius: 2px; background: {t['void']}; }}
QCheckBox::indicator:checked {{ background: {t['acc_fill']}; border-color: {t['acc_fill']}; }}
QCheckBox::indicator:disabled, QCheckBox::indicator:checked:disabled {{ background: transparent; border-color: {t['line']}; }}
QLineEdit {{ background: {t['void']}; border: 1px solid {t['edge']}; border-radius: 3px; padding: 7px 10px; }}
QLineEdit:focus {{ border-color: {t['acc_line']}; }}
QDoubleSpinBox {{ background: {t['void']}; border: 1px solid {t['edge']}; border-radius: 3px; padding: 4px 6px;
                 font-family: '{MONO}'; font-size: 11px; }}
QDoubleSpinBox#pspin QLineEdit {{ background: transparent; border: none; padding: 0 0 0 6px; }}
QDoubleSpinBox#pspin::up-button, QDoubleSpinBox#pspin::down-button {{ width: 0; border: none; }}
QDoubleSpinBox:focus {{ border-color: {t['acc_line']}; }}
QListWidget {{ background: transparent; border: none; outline: none; }}
QListWidget::item {{ border-left: 2px solid transparent; }}
QListWidget::item:selected {{ background: {t['raised']}; color: {t['fg']}; border-left: 2px solid {t['acc_line']}; }}
QListWidget::item:hover:!selected {{ background: {t['raised']}; }}
QPushButton#legend {{ background: transparent; border: none; border-radius: 2px; padding: 3px 8px 3px 6px; text-align: left;
                     font-family: '{MONO}'; font-size: 11px; letter-spacing: .6px; color: {t['fg2']}; }}
QPushButton#legend:hover {{ color: {t['fg']}; background: {t['raised']}; }}
QFrame#pop {{ background: {t['chrome']}; border: 1px solid {t['edge']}; }}
QMenu {{ background: {t['chrome']}; border: 1px solid {t['edge']}; padding: 6px 0; }}
QMenu::item {{ padding: 6px 26px 6px 10px; color: {t['fg']}; }}
QMenu::item:selected {{ background: {t['raised']}; }}
QMenu::item:disabled {{ color: {t['fg3']}; font-family: '{MONO}'; font-size: 11px; }}
QMenu::separator {{ height: 1px; background: {t['line']}; margin: 5px 0; }}
QMenu::icon {{ padding-left: 6px; }}
QScrollBar:vertical {{ background: transparent; width: 6px; }} QScrollBar::handle:vertical {{ background: {t['edge']}; }}
QSlider::groove:horizontal {{ height: 2px; background: {t['edge']}; }}
QSlider::sub-page:horizontal {{ background: {t['acc_line']}; }}
QSlider::handle:horizontal {{ width: 10px; height: 10px; margin: -4px 0; border-radius: 5px; background: {t['acc_ink']}; }}
QSlider::handle:horizontal:disabled {{ background: {t['fg4']}; }}
QComboBox {{ background: {t['void']}; border: 1px solid {t['edge']}; border-radius: 3px; padding: 4px 8px; color: {t['fg']};
            font-family: '{MONO}'; font-size: 11px; letter-spacing: .6px; }}
QComboBox:hover {{ border-color: {t['fg2']}; }}
QComboBox:focus {{ border-color: {t['acc_line']}; }}
QComboBox:disabled {{ color: {t['fg4']}; border-color: {t['line']}; }}
QComboBox::drop-down {{ border: none; width: 18px; }}
QComboBox QAbstractItemView {{ background: {t['chrome']}; color: {t['fg']}; border: 1px solid {t['edge']};
            selection-background-color: {t['raised']}; selection-color: {t['fg']}; outline: none; }}
#depthpanel {{ background: {t['chrome']}; border-left: 1px solid {t['line']}; }}
"""
