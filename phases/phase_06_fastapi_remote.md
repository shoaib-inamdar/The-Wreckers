# 🌐 Phase 6 — FastAPI Remote Control & Live Camera Feed

> **Stop after this phase and tell me "Phase 6 done!" when finished!**

---

## 🎯 Goal

Give your phone a **live window into the robot** and a **virtual joystick** to drive it.

By the end of this phase:
- Your phone browser opens a web app served by the robot's Pi
- You see **live camera feed** from the robot's camera (MJPEG stream)
- You have a **virtual joystick** and a big red **STOP button**
- Commands travel over **WebSocket** — sub-50 ms latency
- A **300 ms watchdog** cuts power if the phone disconnects
- `COMPETITION_LOCK = True` **completely disables** Remote mode (required for official runs)

---

## 🤔 What Is FastAPI?

**FastAPI** is a Python web framework — think of it as a tiny web server you embed inside JARVIS.

| Old way | Phase 6 way |
|---|---|
| You SSH into the Pi and type commands | You open your phone browser |
| No camera feed | Live camera stream |
| No joystick | nipple.js virtual joystick |
| Manual motor calls | WebSocket → Controller → SafetyLayer |

The server is **not** running during competition. `COMPETITION_LOCK = True` locks it out.

---

## 🏗️ Architecture After Phase 6

```
Phone Browser (192.168.x.x:8000)
  │
  ├── GET  /           → serves web/index.html  (the phone app)
  ├── GET  /health     → {"status":"ok","mode":"NORMAL"}
  ├── POST /mode       → switch modes (goes through ModeStateMachine)
  │
  ├── WS /ws/control   → joystick commands phone → robot
  │     │   {"vy": 0.5, "steer": -0.2}
  │     ▼
  │   websocket_handler.py
  │     │  checks COMPETITION_LOCK
  │     │  calls Controller.drive(vy, steer)
  │     ▼
  │   SafetyLayer → SimDriver / RealDriver
  │
  └── WS /ws/camera    → camera frames robot → phone
        │  base64-encoded JPEG every ~100 ms
        ▼
      <img> tag on phone updates in real time
```

---

## 🛠️ New Files This Phase

```
The-Wreckers/
├── src/
│   └── api/
│       ├── __init__.py          ← empty
│       ├── server.py            ← FastAPI app + all routes
│       └── websocket_handler.py ← WebSocket logic, watchdog
└── web/
    └── index.html               ← phone PWA (joystick + camera + STOP)
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Install Dependencies

```bash
uv add fastapi "uvicorn[standard]" python-multipart opencv-python
```

- `fastapi` — the web framework
- `uvicorn[standard]` — the ASGI server that runs FastAPI (includes WebSocket support)
- `python-multipart` — needed for FastAPI form parsing
- `opencv-python` — needed to encode camera frames as JPEG bytes

Verify:
```bash
uv run python -c "import fastapi, uvicorn, cv2; print('All good!')"
```

---

### Step 2 — Create `src/api/__init__.py`

Just an empty file so Python treats `src/api/` as a package.

---

### Step 3 — Create `src/api/websocket_handler.py`

This handles all WebSocket connections. It is **the only place** that calls `Controller.drive()` from a remote command.

```python
import asyncio
import json
import time
from fastapi import WebSocket, WebSocketDisconnect
from config.settings import COMPETITION_LOCK, WATCHDOG_MS


class ControlWebSocketHandler:
    """
    Manages a single phone ↔ robot control WebSocket connection.
    One instance is created per connection and thrown away on disconnect.
    """

    def __init__(self, websocket: WebSocket, controller, safety):
        # Store references to the WebSocket, Controller, and SafetyLayer
        # Set self.last_msg_time = time.monotonic()

    async def run(self) -> None:
        """
        Main loop — accept the connection then repeatedly:
          1. Wait for a message with a timeout of WATCHDOG_MS milliseconds
          2. If timeout fires → call safety.emergency_stop() and close
          3. Parse the JSON message: {"vy": float, "steer": float}
          4. Call controller.drive(vy, steer)
          5. Send back {"ok": True} or {"ok": False, "reason": "..."}
        Handle WebSocketDisconnect gracefully (call safety.emergency_stop()).
        """

    async def _watchdog_loop(self) -> None:
        """
        Runs as a background asyncio task while the connection is live.
        Every 50 ms, check if (time.monotonic() - self.last_msg_time) * 1000
        exceeds WATCHDOG_MS. If so, call safety.emergency_stop() and cancel.
        """


class CameraWebSocketHandler:
    """
    Streams camera frames to the phone as base64-encoded JPEG images.
    One instance per connection.
    """

    def __init__(self, websocket: WebSocket, hal):
        # Store websocket and hal references

    async def run(self) -> None:
        """
        Accept connection. Loop forever:
          1. Call hal.get_camera_frame() → numpy array (480, 640, 3)
          2. Use cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
             to compress to JPEG bytes
          3. base64.b64encode the bytes → ASCII string
          4. Send JSON: {"frame": "<base64 string>"}
          5. await asyncio.sleep(0.1)   ← ~10 fps, easy on the network
        Handle WebSocketDisconnect and any exceptions (log and close cleanly).
        """
```

---

### Step 4 — Create `src/api/server.py`

This is the FastAPI application. It wires everything together.

```python
import asyncio
import uvicorn
from pathlib import Path
from fastapi import FastAPI, WebSocket, HTTPException
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles

from config.settings import COMPETITION_LOCK
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.controller.kinematics import Kinematics
from src.controller.controller import Controller
from src.api.websocket_handler import ControlWebSocketHandler, CameraWebSocketHandler

# ── Hardware stack (always SimDriver until Phase 10) ──────────────────────────
_hal      = SimDriver()
_safety   = SafetyLayer(_hal)
_mode_fsm = ModeStateMachine()
_controller = Controller(_hal, _safety)

# ── FastAPI app ───────────────────────────────────────────────────────────────
app = FastAPI(title="Wrecking Ball Remote", version="0.6.0")

WEB_DIR = Path(__file__).parent.parent.parent / "web"


@app.get("/", response_class=HTMLResponse)
async def serve_phone_app():
    """
    Read web/index.html from disk and return it as HTML.
    This is what your phone opens in its browser.
    If the file doesn't exist, raise HTTPException 404.
    """


@app.get("/health")
async def health():
    """
    Return a JSON dict:
      { "status": "ok",
        "mode": current mode name as string,
        "competition_lock": COMPETITION_LOCK bool }
    """


@app.post("/mode")
async def set_mode(body: dict):
    """
    Body: {"mode": "NORMAL"} or {"mode": "SAFE_PARK"} etc.
    If COMPETITION_LOCK is True, return 403 {"detail": "Competition lock active"}.
    Otherwise call _mode_fsm.transition(target_mode).
    Return {"ok": True, "mode": new_mode_name} or {"ok": False, "reason": "..."}.
    """


@app.websocket("/ws/control")
async def ws_control(websocket: WebSocket):
    """
    If COMPETITION_LOCK is True:
        Accept the connection, send {"error": "Competition lock active"}, then close.
        Return immediately.
    Otherwise:
        Create a ControlWebSocketHandler(websocket, _controller, _safety)
        and await handler.run().
    """


@app.websocket("/ws/camera")
async def ws_camera(websocket: WebSocket):
    """
    Create a CameraWebSocketHandler(websocket, _hal)
    and await handler.run().
    Camera stream is always available (even during competition — for local monitoring).
    """


def start():
    """Entry point: run uvicorn on host='0.0.0.0', port=8000."""
    uvicorn.run("src.api.server:app", host="0.0.0.0", port=8000, reload=False)


if __name__ == "__main__":
    start()
```

---

### Step 5 — Create `web/index.html`

This is the phone app. All styling is inline — one file, no build step needed.

The phone app needs:

1. **nipple.js** — virtual joystick library (load from CDN)
2. **A joystick zone** (big circle, left half of screen)
3. **A STOP button** (big red, right half of screen)
4. **A camera feed** (`<img>` tag, top of screen)
5. **A status bar** (shows mode + connection status)

```
PSEUDOCODE for web/index.html structure:

<!DOCTYPE html>
<html>
<head>
    Set viewport for mobile: width=device-width, initial-scale=1.0
    Load nipple.js from CDN:
        https://cdnjs.cloudflare.com/ajax/libs/nipplejs/0.10.1/nipplejs.min.js
    Style the page:
        body: black background, no scroll, full screen
        #camera-feed: image fills top 40% of screen, object-fit cover
        #status-bar: green text at top, shows "● CONNECTED" or "✕ DISCONNECTED"
        #joystick-zone: left half of bottom 60%, circular, grey tint
        #stop-btn: right half of bottom 60%, huge red button, font-size 2rem
</head>

<body>
    <div id="status-bar">● CONNECTING...</div>
    <img id="camera-feed" src="" alt="Camera feed" />
    <div id="controls">
        <div id="joystick-zone"></div>
        <button id="stop-btn">⛔ STOP</button>
    </div>
</body>

<script>
    // ── WebSocket setup ───────────────────────────────────────────────────────
    const WS_HOST = window.location.host   // e.g. "192.168.1.42:8000"

    // Open control WebSocket
    let ctrlWs = new WebSocket(`ws://${WS_HOST}/ws/control`)

    // Open camera WebSocket
    let camWs = new WebSocket(`ws://${WS_HOST}/ws/camera`)

    // ── Connection events ─────────────────────────────────────────────────────
    ctrlWs.onopen  → set status-bar to "● CONNECTED", green
    ctrlWs.onclose → set status-bar to "✕ DISCONNECTED", red;
                     try to reconnect after 2 seconds

    // ── Camera frames ─────────────────────────────────────────────────────────
    camWs.onmessage = (event) =>
        Parse JSON: data = JSON.parse(event.data)
        Set camera-feed.src = "data:image/jpeg;base64," + data.frame

    // ── Joystick ──────────────────────────────────────────────────────────────
    Create nipple.js joystick in #joystick-zone:
        mode: "static", position: center of zone
        size: 150, color: "white"

    On joystick "move" event:
        angle  = joystick.angle.degree   (0=right, 90=up, 180=left, 270=down)
        force  = joystick.force          (0.0 to 1.0, clamped)

        // Convert polar (angle, force) to Cartesian (vy, steer):
        vy    =  force * sin(angle_rad)   // forward/backward
        steer =  force * cos(angle_rad)   // left/right
        // Clamp both to -1.0..+1.0

        Send JSON over ctrlWs: {"vy": vy, "steer": steer}

    On joystick "end" event:
        Send {"vy": 0.0, "steer": 0.0} to stop the robot

    // ── STOP button ───────────────────────────────────────────────────────────
    stop-btn onclick:
        Send {"vy": 0.0, "steer": 0.0} over ctrlWs
        Also send via fetch POST /mode body {"mode": "SAFE_PARK"}
        Flash the button red for 500 ms

    // ── Heartbeat ─────────────────────────────────────────────────────────────
    Every 200 ms, if joystick is NOT being touched:
        Send {"vy": 0.0, "steer": 0.0} over ctrlWs
        (This keeps the 300 ms watchdog fed)
</script>
</html>
```

> [!IMPORTANT]
> The heartbeat (every 200 ms) is **critical**. Without it, the 300 ms watchdog will fire and stop the robot whenever the joystick is idle between touches.

---

### Step 6 — Run and Test

**Start the server** (in your terminal at `The-Wreckers/`):
```bash
uv run python -m src.api.server
```

**Check the health endpoint** (in a second terminal or browser):
```bash
uv run python -c "import urllib.request, json; r=urllib.request.urlopen('http://localhost:8000/health'); print(json.loads(r.read()))"
```
Expected: `{'status': 'ok', 'mode': 'NORMAL', 'competition_lock': False}`

**Check the HTML is served:**
```bash
uv run python -c "import urllib.request; r=urllib.request.urlopen('http://localhost:8000/'); print(r.status, 'OK' if b'nipple' in r.read() else 'MISSING nipplejs')"
```
Expected: `200 OK`

**Open on your phone:**  
Find your laptop's IP (`ipconfig` in Windows → look for IPv4 under Wi-Fi).  
Open `http://192.168.x.x:8000` in your phone browser.  
You should see the app immediately.

---

### Step 7 — Write Tests

Create `tests/test_api.py`:

```python
import pytest
from fastapi.testclient import TestClient
from src.api.server import app

client = TestClient(app)


def test_health_returns_ok():
    """GET /health → 200, body has 'status': 'ok'"""


def test_phone_app_is_served():
    """GET / → 200, body contains 'nipple' (nipple.js CDN link)"""


def test_competition_lock_blocks_ws_control(monkeypatch):
    """
    Monkeypatch config.settings.COMPETITION_LOCK = True,
    then connect to WS /ws/control.
    Expect to receive a JSON message with 'error' key, then connection closes.
    """


def test_mode_post_changes_mode():
    """
    POST /mode {"mode": "SAFE_PARK"} → {"ok": True, "mode": "SAFE_PARK"}
    (only works if COMPETITION_LOCK is False)
    """
```

Run tests:
```bash
uv run pytest tests/test_api.py -v
```

---

## 📁 Files Changed

| File | Action |
|------|--------|
| `src/api/__init__.py` | CREATE — empty package marker |
| `src/api/server.py` | CREATE — FastAPI app, all HTTP + WS routes |
| `src/api/websocket_handler.py` | CREATE — WS handlers + 300 ms watchdog |
| `web/index.html` | CREATE — phone PWA, joystick + camera + STOP |
| `tests/test_api.py` | CREATE — 4 API tests |

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| `uvicorn` runs but phone can't connect | Make sure you used `host="0.0.0.0"` not `"127.0.0.1"`. Phone needs LAN access. |
| Camera feed shows black frame | That's correct — `SimDriver.get_camera_frame()` returns a black numpy array. It'll be real on Phase 10 |
| Joystick sends commands but robot stops immediately | Missing heartbeat — idle joystick must still send `{"vy":0, "steer":0}` every 200 ms |
| `import cv2` fails | Run `uv add opencv-python` again |
| WebSocket closes instantly | Check server logs — likely a Python exception in `run()`. Add a try/except and print the error |
| `/mode` returns 422 | Your POST body must be `Content-Type: application/json`, e.g. `{"mode": "SAFE_PARK"}` |
| `COMPETITION_LOCK` change doesn't take effect | You edited `config/settings.py` but didn't restart the server — always restart after config changes |

---

## ✅ Success Checklist

- [ ] `uv run python -m src.api.server` starts with no errors
- [ ] `GET /health` returns `{"status": "ok", ...}`
- [ ] `GET /` returns 200 with nipple.js CDN link in the body
- [ ] Phone browser opens the app and shows the joystick + STOP button
- [ ] Camera div shows (black in sim — that's fine)
- [ ] Moving joystick prints `[SIM] Motors → B=...  L=...  R=...` in server terminal
- [ ] STOP button prints `[SAFETY] ⚠️  EMERGENCY STOP` in terminal
- [ ] `uv run pytest tests/test_api.py -v` → 4 tests pass
- [ ] Setting `COMPETITION_LOCK = True` in `settings.py` and restarting — WS control returns lock error

---

## 🎉 Phase 6 Complete!

Remote control from your phone — that's a **real robot interface** now! 🚀📱

You just built a system where:
- The robot is a **web server**
- Your phone is the **client**
- WebSocket gives you **real-time, two-way communication**
- The 300 ms watchdog means the robot **always stops safely** if your phone drops

---

## 👀 Next Up — Phase 7: JARVIS LLM Bridge

In Phase 7, we give the robot a **voice and a brain**:
- Phone mic → speech-to-text (browser Web Speech API)
- Text → **Gemini Flash** decides what to do
- Gemini output → validated against an allowed-actions list
- Action → `Controller.drive()` or mode change
- TTS response → phone speaks back to you

The LLM **never** directly controls motors. It only picks from a whitelist of safe named actions. 🧠

