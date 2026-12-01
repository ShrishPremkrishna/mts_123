import pytest


@pytest.fixture(autouse=True)
def _no_ssh_probe(monkeypatch):
    """Tests never touch the network: every robots.json ssh host 'answers' (app._ssh_via keeps it)."""
    from fc import app
    monkeypatch.setattr(app, "ssh_port_open", lambda host, timeout=None: True)
