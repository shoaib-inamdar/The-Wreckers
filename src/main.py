"""
main.py — Wrecking Ball autonomous competition entry point.

Usage:
  uv run python src/main.py               # simulation mode
  uv run python src/main.py --real        # real hardware (Raspberry Pi only)
  uv run python src/main.py --debug       # verbose logging

Kill switch:
  - Physical: GPIO pin 21 (KILL_SWITCH_GPIO_PIN, active-low button) → triggers emergency_stop()
  - Remote:   POST /kill  via HTTP or WebSocket type="kill"
  - Keyboard: Ctrl-C (SIGINT)
  - Systemd:  SIGTERM (sent by  systemctl stop wrecking_ball)

Log file:  logs/main.log  (also streamed to stderr)
"""

import argparse
import logging
import os
import signal
import sys
import threading
import time
from pathlib import Path

# ── Logging setup (file + console) ───────────────────────────────────────────
LOG_DIR = Path(__file__).resolve().parents[1] / "logs"
LOG_DIR.mkdir(exist_ok=True)

_log_file   = LOG_DIR / "main.log"
_log_format = "%(asctime)s  %(levelname)-8s  %(name)s — %(message)s"

logging.basicConfig(
    level=logging.DEBUG,          # will be narrowed by handler levels
    format=_log_format,
    handlers=[
        logging.FileHandler(_log_file, encoding="utf-8"),
        logging.StreamHandler(sys.stderr),
    ],
)
log = logging.getLogger("main")

# ── Project imports ───────────────────────────────────────────────────────────
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from config.settings import COMPETITION_LOCK, USE_REAL_HARDWARE, KILL_SWITCH_GPIO_PIN
from src.safety.safety_layer   import SafetyLayer
from src.controller.controller import Controller
from src.perception.perception import Perception
from src.navigator.course_navigator import CourseNavigator

# ── Globals shared between threads ───────────────────────────────────────────
_safety:  SafetyLayer | None = None
_running: bool               = True

LOOP_HZ = 20   # 20 Hz control loop


# ── Signal handlers ──────────────────────────────────────────────────────────

def _handle_signal(sig, frame):
    """SIGINT (Ctrl-C) or SIGTERM from systemd — graceful shutdown."""
    global _running
    signame = signal.Signals(sig).name
    log.warning("[MAIN] Received %s — initiating graceful shutdown.", signame)
    _running = False
    if _safety is not None:
        _safety.emergency_stop()


signal.signal(signal.SIGINT,  _handle_signal)
signal.signal(signal.SIGTERM, _handle_signal)


# ── Physical kill switch thread (GPIO 26) ─────────────────────────────────

def _physical_kill_watcher():
    """
    Watch GPIO 26 for a LOW pulse (active-low button to GND).
    Triggers emergency_stop() immediately when pressed.
    Only active when pigpio is available (i.e. on the Pi).
    """
    try:
        import pigpio
    except ImportError:
        log.info("[KILL] pigpio not available — physical kill switch disabled.")
        return

    KILL_PIN = KILL_SWITCH_GPIO_PIN
    pi = pigpio.pi()
    if not pi.connected:
        log.warning("[KILL] pigpio daemon not running — physical kill disabled.")
        return

    pi.set_mode(KILL_PIN, pigpio.INPUT)
    pi.set_pull_up_down(KILL_PIN, pigpio.PUD_UP)
    log.info("[KILL] Physical kill switch watching GPIO %d.", KILL_PIN)

    while _running:
        if pi.read(KILL_PIN) == 0:          # button pressed → pin pulled LOW
            log.critical("[KILL] ⚡ Physical kill switch FIRED!")
            if _safety is not None:
                _safety.emergency_stop()
            time.sleep(2.0)                 # debounce
        time.sleep(0.05)

    pi.stop()


# ── FastAPI HTTP server thread ───────────────────────────────────────────────

def _start_api_server():
    """
    Start the FastAPI/uvicorn API server in a background thread.
    The /kill endpoint immediately triggers emergency_stop().
    """
    try:
        import uvicorn
        from fastapi import FastAPI
        from fastapi.staticfiles import StaticFiles
        from fastapi.responses import JSONResponse
    except ImportError:
        log.warning("[API] uvicorn / fastapi not installed — web UI disabled.")
        log.warning("[API]   Install with: uv add fastapi uvicorn")
        return

    app = FastAPI(title="Wrecking Ball API")

    # Mount web UI static files
    _web_dir = Path(__file__).resolve().parents[1] / "web"
    if _web_dir.exists():
        app.mount("/", StaticFiles(directory=str(_web_dir), html=True), name="static")

    @app.get("/health")
    def health():
        return {"status": "ok", "mode": "RUNNING" if _running else "STOPPED"}

    @app.post("/kill")
    def kill_endpoint():
        """Remote kill switch — POST /kill  triggers emergency stop."""
        global _running
        log.critical("[API] 🔴 Remote /kill received!")
        _running = False
        if _safety is not None:
            _safety.emergency_stop()
        return JSONResponse({"killed": True}, status_code=200)

    # Import the WebSocket handler if it exists
    try:
        from src.api.websocket_handler import router as ws_router
        app.include_router(ws_router)
        log.info("[API] WebSocket handler mounted.")
    except ImportError:
        log.warning("[API] No websocket_handler — WebSocket disabled.")

    log.info("[API] Starting HTTP server on 0.0.0.0:8000 …")
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="warning")


# ── Startup banner ────────────────────────────────────────────────────────────

def _print_banner():
    lines = [
        "╔══════════════════════════════════════════════════╗",
        "║          🏆  WRECKING BALL ROBOT  🏆              ║",
        f"║   COMPETITION_LOCK = {str(COMPETITION_LOCK):<6}  USE_REAL = {str(USE_REAL_HARDWARE):<6}  ║",
        "╚══════════════════════════════════════════════════╝",
    ]
    for line in lines:
        log.info(line)
        print(line)


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    global _safety, _running

    parser = argparse.ArgumentParser()
    parser.add_argument("--real",  action="store_true", help="Force real hardware mode")
    parser.add_argument("--debug", action="store_true", help="Verbose DEBUG logging to console")
    args = parser.parse_args()

    if args.debug:
        logging.getLogger().setLevel(logging.DEBUG)
        for h in logging.getLogger().handlers:
            h.setLevel(logging.DEBUG)
    else:
        # Keep file at DEBUG, console at INFO
        logging.getLogger().handlers[0].setLevel(logging.DEBUG)   # file
        logging.getLogger().handlers[1].setLevel(logging.INFO)    # console

    _print_banner()

    use_real = USE_REAL_HARDWARE or args.real

    # ── Hardware ──────────────────────────────────────────────────────────────
    if use_real:
        log.info("[MAIN] Loading RealDriver …")
        from src.drivers.real_driver import RealDriver
        hal = RealDriver()
    else:
        log.info("[MAIN] Loading SimDriver (no hardware) …")
        from src.drivers.sim_driver import SimDriver
        hal = SimDriver()

    _safety    = SafetyLayer(hal)
    controller = Controller(hal, _safety)
    perception = Perception()
    navigator  = CourseNavigator(controller, dt=1.0 / LOOP_HZ, hal=hal)

    hal.update_display("STARTING", 11.1)

    # ── Background threads ────────────────────────────────────────────────────
    kill_thread = threading.Thread(target=_physical_kill_watcher, daemon=True)
    kill_thread.start()

    api_thread = threading.Thread(target=_start_api_server, daemon=True)
    api_thread.start()

    # Give the API server a moment to start before the main loop blocks
    time.sleep(0.5)

    log.info("[MAIN] ✅ All systems ready. Starting course run …")
    hal.update_display("RUNNING", 11.1)

    dt = 1.0 / LOOP_HZ
    navigator.start()

    try:
        while _running:
            t0 = time.monotonic()

            frame  = hal.get_camera_frame()
            imu    = hal.read_imu()
            result = perception.process(frame, imu=imu)   # stabilizer applied here

            navigator.step(dt)

            # Safety watchdog feed
            _safety.tick()

            # Pacing
            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)

    except Exception as exc:
        log.exception("[MAIN] Unexpected exception in main loop: %s", exc)

    finally:
        log.info("[MAIN] Shutting down …")
        _safety.emergency_stop()
        hal.update_display("SAFE_PARK", 0.0)
        hal.shutdown()

        try:
            score = navigator.score()
            log.info(
                "[MAIN] Run complete. Score: %.1f s  Penalties: %d",
                score, getattr(navigator, "_penalties", 0)
            )
        except Exception:
            log.warning("[MAIN] Could not read final score.")

        log.info("[MAIN] Goodbye! 👋")


if __name__ == "__main__":
    main()
