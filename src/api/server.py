import json
import logging
import uvicorn
from pathlib import Path
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import HTMLResponse

from config.settings import COMPETITION_LOCK
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.controller.controller import Controller
from src.api.websocket_handler import ControlWebSocketHandler, CameraWebSocketHandler
from src.modes.mode_enum import Mode
from src.llm_bridge.actions import build_action_registry, execute_action   # BUG FIX: was wrong path "llm_bridge.actions"
from src.llm_bridge.llm_bridge import ask_jarvis                           # BUG FIX: was wrong path "llm_bridge.llm_bridge"

logging.basicConfig(level=logging.INFO)
log = logging.getLogger(__name__)

from config.settings import USE_REAL_HARDWARE
if USE_REAL_HARDWARE:
    from src.drivers.real_driver import RealDriver
    _hal=RealDriver()
else:
    _hal=SimDriver()
_safety     = SafetyLayer(_hal)
_mode_fsm   = ModeStateMachine(_safety)
_controller = Controller(_hal, _safety)

# Build the JARVIS action registry (binds actions to the live hardware stack)
build_action_registry(_controller, _safety, _mode_fsm)

# ── FastAPI app ────────────────────────────────────────────────────────────────
app = FastAPI(title="Wrecking Ball Remote", version="0.7.0")

WEB_DIR = Path(__file__).parent.parent.parent / "web"


@app.get("/", response_class=HTMLResponse)
async def serve_phone_app():
    """Serve the phone web app from web/index.html."""
    index = WEB_DIR / "index.html"
    if not index.exists():
        raise HTTPException(status_code=404, detail="web/index.html not found")
    return HTMLResponse(content=index.read_text(encoding="utf-8"))


@app.post("/kill")
async def kill_endpoint():
    """
    Remote kill switch — POST /kill immediately triggers emergency stop.
    Also responds to WebSocket type="kill" (handled in ControlWebSocketHandler).
    """
    log.critical("[API] 🔴 Remote /kill endpoint hit!")
    _safety.emergency_stop()
    return {"killed": True}


@app.get("/health")
async def health():
    """Return current status — used by the phone app to check connectivity."""
    return {
        "status": "ok",
        "mode": _mode_fsm.mode.name,
        "competition_lock": COMPETITION_LOCK,
    }


@app.post("/mode")
async def set_mode(body: dict):
    """
    Switch the robot's operating mode.
    Body: {"mode": "NORMAL"} | {"mode": "SAFE_PARK"} | {"mode": "REMOTE"} etc.
    Returns 403 if COMPETITION_LOCK is active.
    """
    if COMPETITION_LOCK:
        raise HTTPException(status_code=403, detail="Competition lock active")

    mode_name: str = body.get("mode", "")
    try:
        target = Mode[mode_name.upper()]
    except KeyError:
        raise HTTPException(
            status_code=422,
            detail=f"Unknown mode '{mode_name}'. Valid: {[m.name for m in Mode]}"
        )

    ok = _mode_fsm.request_mode(target)
    return {
        "ok": ok,
        "mode": _mode_fsm.mode.name,
        "reason": None if ok else "Must return to SAFE_PARK first, or mode is locked",
    }


@app.websocket("/ws/control")
async def ws_control(websocket: WebSocket):
    """
    Joystick commands from phone. Blocked when COMPETITION_LOCK is True.
    Message: {"vy": float, "steer": float}
    """
    if COMPETITION_LOCK:
        await websocket.accept()
        await websocket.send_text(json.dumps({"error": "Competition lock active"}))
        await websocket.close()
        return

    handler = ControlWebSocketHandler(websocket, _controller, _safety)
    await handler.run()


@app.websocket("/ws/camera")
async def ws_camera(websocket: WebSocket):
    """
    Live camera frames streamed to phone.
    Always available — even during competition (local monitoring only).
    """
    handler = CameraWebSocketHandler(websocket, _hal)
    await handler.run()


@app.websocket("/ws/jarvis")
async def ws_jarvis(websocket: WebSocket):
    """
    Voice command pipeline:
    Phone sends:  {"text": "go forward slowly"}
    Server reply: {"spoken": "Moving forward at 20% speed.", "action": "drive_forward"}
    """
    if COMPETITION_LOCK:
        await websocket.accept()
        await websocket.send_text(json.dumps({"error": "Competition lock active"}))
        await websocket.close()
        return

    await websocket.accept()
    try:
        while True:
            raw      = await websocket.receive_text()
            data     = json.loads(raw)
            user_text = data.get("text", "").strip()

            if not user_text:
                continue

            decision = ask_jarvis(user_text)
            spoken   = execute_action(decision["action"], decision.get("params", {}))
            decision["spoken"] = spoken

            await websocket.send_text(json.dumps(decision))

    except WebSocketDisconnect:
        _safety.emergency_stop()
    except Exception as exc:
        log.error("[WS-JARVIS] %s", exc)
        _safety.emergency_stop()


def start():
    """Entry point: start the uvicorn server on the LAN."""
    uvicorn.run("src.api.server:app", host="0.0.0.0", port=8000, reload=False)


if __name__ == "__main__":
    start()
