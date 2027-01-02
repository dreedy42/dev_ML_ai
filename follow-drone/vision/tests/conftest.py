import pathlib
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))


@pytest.fixture(autouse=True)
def no_flight_logger(request, monkeypatch):
    """Runs started by the other tests must not leave logs of the flight logger in the real logs folder."""
    if request.module.__name__ != "test_blackbox":
        from followdrone import blackbox
        monkeypatch.setattr(blackbox, "Box", lambda folder: SimpleNamespace(error="", close=lambda: None))
