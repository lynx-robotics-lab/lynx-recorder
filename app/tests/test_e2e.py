"""End to end, offscreen, no lidars: rigd replays a pcap -> preview -> record 5 s -> stop -> open in Replay -> step -> theme and colours -> Sync."""
import os
import shlex
import signal
import time

import pytest
import rigpy

from lynx_recorder.live.screen import LiveScreen
from lynx_recorder.main_window import MainWindow
from lynx_recorder.replay import player as P
from lynx_recorder.settings import Settings
from lynx_recorder.sync.screen import SyncScreen
from test_live import rigd_pids, wait_until


def test_preview_record_replay_theme_sync(qapp, xdg, mini_session_files, monkeypatch):
    args = ['--replay-pcap', mini_session_files['pcap'], '--replay-correction', mini_session_files['session'] / 'hesai_correction.dat',
            '--rate', 600, '--loop']
    monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', shlex.join(str(a) for a in args))
    win = MainWindow(Settings())
    rigd, live = win.rigd, win.findChildren(LiveScreen)[0]
    ended = []
    rigd.ended.connect(ended.append)
    try:
        # 5 s of preview: frames reach the viewport
        rigd.start('preview')
        wait_until(qapp, lambda: rigd.view()['state'] == 'running')
        t0 = time.monotonic()
        wait_until(qapp, lambda: len(live.view.data) > 1000, 10)
        while time.monotonic() - t0 < 5:
            qapp.processEvents()
            time.sleep(0.01)
        assert rigd.view()['state'] == 'running' and len(live.view.data) > 1000

        # record 5 s, stop: the session lands in the library and rigd goes back to preview
        live.name.setText('e2e')
        live.rec.click()
        wait_until(qapp, lambda: rigd.view()['mode'] == 'record' and rigd.view()['state'] == 'running')
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5:
            qapp.processEvents()
            time.sleep(0.01)
        live.rec.click()
        wait_until(qapp, lambda: ended and rigd.view()['mode'] == 'preview' and rigd.view()['state'] == 'running', 20)
        session = ended[0]
        assert session.endswith('_e2e') and rigpy.Session(session).frame_count('hesai') > 11

        # Replay: open it from the library, step 10 frames
        win.go(1)
        pl = win.replay_player
        pl.open(session)
        wait_until(qapp, lambda: pl.ix is not None and str(pl.ix.path) == session and pl.shown is not None)
        for i in range(1, 11):
            pl.step(+1, P.FUSED)
            wait_until(qapp, lambda: pl.shown == pl.wanted)
            assert pl.shown[0] == i
        replay = win.stack.widget(1)
        assert replay.view.readout[0] == '11'  # displayed frame number is 1-based

        # theme and point colours rebuild the window without losing the open recording
        win.set_theme('White')
        replay = win.stack.widget(1)
        wait_until(qapp, lambda: pl.shown == pl.wanted and replay.view.readout[0] == '11')
        replay.view.set_color('liv', '#00839e')
        replay = win.stack.widget(1)
        wait_until(qapp, lambda: pl.shown == pl.wanted and len(replay.view.data) > 0)
        assert str(pl.ix.path) == session and win.grab().width() > 0

        # Sync renders (its probes never reach the lidars: conftest)
        win.go(3)
        sync = win.stack.widget(3)
        assert isinstance(sync, SyncScreen)
        wait_until(qapp, lambda: sync.res is not None)
        assert sync.grab().width() > 0 and sync.isVisibleTo(win)
    finally:
        pid = rigd.pid
        rigd.stop_sync(5)
        for p in ([pid] if pid else []) + rigd_pids(str(xdg.parent / 'run')):
            try:
                os.kill(p, signal.SIGKILL)
            except ProcessLookupError:
                pass
        win.close()
