"""Every crate and package carries the app's version (CHANGELOG.md release steps)."""
import re
from pathlib import Path

from lynx_recorder import __version__

ROOT = Path(__file__).resolve().parents[2]


def test_versions_match_and_are_in_changelog():
    files = [*ROOT.glob('core/*/Cargo.toml'), ROOT / 'core/rigpy/pyproject.toml', ROOT / 'app/pyproject.toml']
    for f in files:
        v = re.search(r'^version = "([^"]+)"', f.read_text(), re.M)
        assert v and v.group(1) == __version__, f
    assert f'## [{__version__}]' in (ROOT / 'CHANGELOG.md').read_text()
