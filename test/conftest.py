import os
from pathlib import Path
import sys

import pytest

# tether without a ROS build: $TETHER_DIR, else beside this repo (src/tether), else $ROS_WS/src/tether.
try:
    import tether  # noqa: F401
except ImportError:
    ws = os.environ.get('ROS_WS')
    for root in (os.environ.get('TETHER_DIR'), Path(__file__).resolve().parents[2] / 'tether',
                 ws and Path(ws) / 'src' / 'tether'):
        if root and (Path(root) / 'tether' / 'pinmap.py').is_file():
            sys.path.insert(0, str(root))
            break


@pytest.fixture(autouse=True)
def _no_vessel(monkeypatch):
    """No vessel profile unless a test names one, so a developer's vessel env never flips load_config."""
    monkeypatch.delenv('ASTRO_NETWORK_ENV', raising=False)
    monkeypatch.delenv('ROS_WS', raising=False)
    monkeypatch.delenv('MHSEALS_HARDWARE_CONFIG', raising=False)
    monkeypatch.delenv('TETHER_MAP', raising=False)
