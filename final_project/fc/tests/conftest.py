import json
import shutil
from pathlib import Path

import pytest

TEST_FIELD = Path(__file__).parent / "data" / "field.json"   # the geometry the tests are written against


@pytest.fixture(autouse=True)
def _no_ssh_probe(monkeypatch):
    """Tests never touch the network: every robots.json ssh host 'answers' (app._ssh_via keeps it)."""
    from fc import app
    monkeypatch.setattr(app, "ssh_port_open", lambda host, timeout=None: True)


@pytest.fixture(scope="session")
def _test_config(tmp_path_factory):
    """A copy of fc/config whose field.json is data/field.json (no local eye_cal.json or link key)."""
    from fc.core import CONFIG
    d = tmp_path_factory.mktemp("site") / "config"
    shutil.copytree(CONFIG, d, ignore=shutil.ignore_patterns("eye_cal*.json", "link.key"))
    shutil.copy(TEST_FIELD, d / "field.json")
    bp = d / "ball_profiles.json"   # which ball is in use is per site too: tests start on purple (data/field.json's radius)
    if bp.exists():
        b = json.loads(bp.read_text())
        b["active"] = "purple"
        bp.write_text(json.dumps(b))
        (d / "ball_color.json").write_text(json.dumps({"colors": b["profiles"]["purple"]["colors"], "profile": "purple",
                                                       "how": "test copy", "saved": ""}))
    return d


@pytest.fixture(autouse=True)
def _no_site_field(monkeypatch, _test_config):
    """config/field.json is per site (corner-tag centres, goal mouth), so no test reads it: App builds its Field
    from the test copy; tests that build a Field use load_field(TEST_FIELD)."""
    from fc import app
    monkeypatch.setattr(app, "CONFIG", _test_config)
