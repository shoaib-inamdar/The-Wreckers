import json
import pytest
from fastapi.testclient import TestClient


# ── Import the app AFTER patching so module-level globals use the patched value ─
from src.api.server import app

client = TestClient(app)


# ── 1. Health endpoint ─────────────────────────────────────────────────────────

def test_health_returns_ok():
    """GET /health → 200, body has 'status': 'ok'."""
    r = client.get("/health")
    assert r.status_code == 200
    body = r.json()
    assert body["status"] == "ok"
    assert "mode" in body
    assert "competition_lock" in body


# ── 2. Phone app HTML ──────────────────────────────────────────────────────────

def test_phone_app_is_served():
    """GET / → 200, body contains nipplejs CDN link."""
    r = client.get("/")
    assert r.status_code == 200
    assert "nipple" in r.text.lower()


# ── 3. Competition lock blocks control WebSocket ───────────────────────────────

def test_competition_lock_blocks_ws_control(monkeypatch):
    """When COMPETITION_LOCK=True the control WS returns an error and closes."""
    import src.api.server as srv
    monkeypatch.setattr(srv, "COMPETITION_LOCK", True)

    with client.websocket_connect("/ws/control") as ws:
        msg = json.loads(ws.receive_text())
        assert "error" in msg
        assert "lock" in msg["error"].lower()


# ── 4. Mode switch via POST ────────────────────────────────────────────────────

def test_mode_post_changes_mode():
    """POST /mode {"mode":"NORMAL"} → ok, then back to SAFE_PARK."""
    import src.api.server as srv
    # Make sure lock is off and we're in SAFE_PARK first
    from src.modes.mode_enum import Mode
    srv._mode_fsm.current = Mode.SAFE_PARK

    r = client.post("/mode", json={"mode": "NORMAL"})
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is True
    assert body["mode"] == "NORMAL"


def test_mode_post_unknown_mode_returns_422():
    """POST /mode with a garbage mode name → 422."""
    r = client.post("/mode", json={"mode": "TURBO_WARP_DRIVE"})
    assert r.status_code == 422


def test_mode_post_competition_lock_returns_403(monkeypatch):
    """POST /mode with COMPETITION_LOCK=True → 403."""
    import src.api.server as srv
    monkeypatch.setattr(srv, "COMPETITION_LOCK", True)
    r = client.post("/mode", json={"mode": "REMOTE"})
    assert r.status_code == 403

