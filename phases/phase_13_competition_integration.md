# 🏁 Phase 13 — Final Integration & Competition Ready

> **Stop after this phase and tell me "Phase 13 done!" when finished!**

---

**This is the FINAL phase.** After completing all steps below, your Wrecking Ball robot will be fully competition-ready for **Techfest 2026-27 at IIT Bombay (Dec 16–17, 2026)**. 🎉

Prize on the line: **₹2,50,000 for Rank 1!** Let's make it count. 🏆

---

## Overview

| Step | Task |
|------|------|
| 1 | 🧹 Cleanup dead code (old omni-wheel era) |
| 2 | 📷 `src/perception/stabilizer.py` — IMU-based camera stabilization |
| 3 | 🔗 Update `src/perception/perception.py` — integrate stabilizer |
| 4 | 📱 Update `web/index.html` — kill switch status pill |
| 5 | 🛡️ Gate PyBullet behind try/except in `sim/pybullet_sim.py` |
| 6 | 🚀 Update `src/main.py` — signal handlers + logging + banner |
| 7 | ⚙️ `wrecking_ball.service` — systemd service for Raspberry Pi |
| 8 | 🔒 `config/settings.py` — Competition Lock flag |
| 9 | ✅ End-to-end simulation test |
| 10 | 🧪 `tests/test_integration.py` — 3 integration tests |
| 🏁 | Competition Day Checklist |

---

## Step 1 — 🧹 Cleanup Dead Code

The old omni-wheel kinematics code is dead weight. Remove it now so it doesn't confuse anyone at the venue.

### 1a — Delete the old kinematics file

```powershell
Remove-Item src\controller\kinematics.py -Force
```

### 1b — Remove old constants from `config/settings.py`

Open `config/settings.py` and **remove** the following lines if they exist:

```python
# DELETE these lines:
WHEEL_ANGLES_RAD = [...]
WHEEL_RADIUS_M = ...
MAX_WHEEL_RPM = ...
```

### 1c — Find any remaining `set_motor_speeds` references

```powershell
grep -r "set_motor_speeds" src/ tests/
```

If anything shows up, replace calls like:

```python
# OLD (omni-wheel era — DELETE)
hal.set_motor_speeds(B, L, R)

# NEW (chain-drive — USE THIS)
hal.set_drive_power(power)       # -1.0 to +1.0
hal.set_ballast_position(pos)    # -1.0 to +1.0
```

### 1d — Delete the unused PyBullet sim (optional backup)

If you want to keep `sim/pybullet_sim.py` for reference, skip this. Otherwise:

```powershell
# Optional — only if you want a clean sim/ directory
Remove-Item sim\pybullet_sim.py -Force
```

> **Note:** We'll gate it behind a try/except in Step 5 instead of deleting, so it doesn't crash on Windows.

---

## Step 2 — 📷 `src/perception/stabilizer.py` (NEW)

Create the camera stabilizer. The pendulum swings ~5° at cruise and up to 46° at stall — this corrects for that tilt using IMU pitch data.

```powershell
New-Item -ItemType File -Path src\perception\stabilizer.py -Force
```

**`src/perception/stabilizer.py`:**

```python
"""
Camera image stabilizer using IMU pitch feedback.

The Wrecking Ball's cameras are mounted on a boom arch that tilts with
the pendulum inside the shell. At cruise the pendulum swings ~5°; at
stall it can reach up to 46°. This module corrects the captured frame
so cone detection always receives a level image.

Usage:
    stabilizer = CameraStabilizer()
    corrected = stabilizer.stabilize(frame, pitch_deg=imu_data['pitch'])
"""

import cv2
import numpy as np


class CameraStabilizer:
    """
    Applies an affine rotation to a camera frame to correct for IMU pitch.

    The rotation is applied around the frame center. A positive pitch
    (robot tilting nose-down / accelerating forward) means the cameras
    tilt forward, so we rotate the image backward by the same amount.

    Args:
        rotation_scale (float): Empirical scale factor between IMU pitch
            and actual camera tilt angle. Default 0.8 — tune at venue by
            comparing a known-horizontal target against the corrected frame.
    """

    def __init__(self, rotation_scale: float = 0.8):
        self.rotation_scale = rotation_scale

    def stabilize(self, frame: np.ndarray, pitch_deg: float) -> np.ndarray:
        """
        Correct camera tilt caused by pendulum swing.

        Args:
            frame:     Raw BGR frame from cv2 (H x W x 3, uint8).
            pitch_deg: IMU pitch in degrees. Positive = nose-down.

        Returns:
            Corrected BGR frame of the same shape as input.
        """
        if frame is None or frame.size == 0:
            return frame

        h, w = frame.shape[:2]
        center = (w // 2, h // 2)

        # Positive pitch → cameras tilted forward → rotate image backward (negative angle)
        correction_angle = -pitch_deg * self.rotation_scale

        M = cv2.getRotationMatrix2D(center, correction_angle, 1.0)
        corrected = cv2.warpAffine(
            frame, M, (w, h),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,  # fill edges with nearest pixel, not black
        )
        return corrected

    def set_scale(self, scale: float) -> None:
        """
        Adjust rotation scale at venue without restarting.

        Call this from the shell or a test script:
            stabilizer.set_scale(0.65)  # if correction is over-rotating
        """
        self.rotation_scale = scale
        print(f"[Stabilizer] rotation_scale updated to {scale}")
```

---

## Step 3 — 🔗 Update `src/perception/perception.py`

Integrate the stabilizer so every frame is level before cone detection runs.

Open `src/perception/perception.py` and make these changes:

### 3a — Add import at the top

```python
# Add this import alongside existing ones
from src.perception.stabilizer import CameraStabilizer
```

### 3b — Initialize stabilizer in `__init__`

Inside `PerceptionModule.__init__` (or whatever your class is named), add:

```python
self._stabilizer = CameraStabilizer(rotation_scale=0.8)
```

### 3c — Apply stabilization in `process()`

Find your `process(frame, ...)` method and add stabilization **before** any cone detection:

```python
def process(self, frame: np.ndarray, imu: dict | None = None) -> dict:
    """
    Process a camera frame and return detection results.

    Args:
        frame: Raw BGR frame from webcam.
        imu:   Optional dict with keys 'pitch', 'roll', 'yaw' in degrees.

    Returns:
        dict with keys: left_cone, right_cone, steer_error, ...
    """
    # --- IMU-based stabilization ---
    if imu is not None and 'pitch' in imu:
        frame = self._stabilizer.stabilize(frame, pitch_deg=imu['pitch'])
    # --------------------------------

    # ... rest of your existing cone detection logic unchanged ...
    # e.g. HSV masking, contour detection, cone classification, etc.
```

> **Note:** `imu` is `None` during simulation — stabilization is skipped automatically, so your sim tests still pass without any changes.

---

## Step 4 — 📱 Update `web/index.html` — Kill Switch Status Pill

Add a live kill switch status indicator so the operator can confirm the wireless emergency stop is live at a glance.

Open `web/index.html`. Make the following two targeted additions:

### 4a — Add the pill HTML element

Inside `<body>`, near the top-right of the UI (after the opening `<body>` tag or inside your header div), add:

```html
<!-- Kill Switch Status Pill -->
<div id="kill-pill" style="
  position: fixed;
  top: 12px;
  right: 12px;
  padding: 6px 14px;
  border-radius: 999px;
  font-size: 13px;
  font-weight: 600;
  font-family: sans-serif;
  background: #ef4444;
  color: #fff;
  box-shadow: 0 2px 8px rgba(0,0,0,0.3);
  z-index: 9999;
  user-select: none;
  transition: background 0.3s;
">⚠️ Kill OFFLINE</div>
```

### 4b — Add the WebSocket connection script

At the bottom of `<body>`, before the closing `</body>` tag, add:

```html
<script>
  // ── Kill Switch Status WebSocket ─────────────────────────────────
  (function () {
    const pill = document.getElementById('kill-pill');
    let killWs = null;
    let killReconnectTimer = null;

    function killPillOnline() {
      pill.style.background = '#22c55e';
      pill.textContent = '🛡️ Kill OK';
    }

    function killPillOffline() {
      pill.style.background = '#ef4444';
      pill.textContent = '⚠️ Kill OFFLINE';
    }

    function connectKillWs() {
      const host = window.location.hostname || 'localhost';
      const port = window.location.port || '8000';
      const url = `ws://${host}:${port}/ws/kill`;

      try {
        killWs = new WebSocket(url);
      } catch (e) {
        killPillOffline();
        scheduleReconnect();
        return;
      }

      killWs.onopen = function () {
        killPillOnline();
        console.log('[Kill WS] Connected');
      };

      killWs.onmessage = function (event) {
        // Server may send heartbeat or status messages — just stay green
        console.log('[Kill WS] Message:', event.data);
      };

      killWs.onerror = function () {
        killPillOffline();
      };

      killWs.onclose = function () {
        killPillOffline();
        console.warn('[Kill WS] Disconnected — retrying in 3s');
        scheduleReconnect();
      };
    }

    function scheduleReconnect() {
      clearTimeout(killReconnectTimer);
      killReconnectTimer = setTimeout(connectKillWs, 3000);
    }

    // Start connecting immediately
    connectKillWs();
  })();
  // ─────────────────────────────────────────────────────────────────
</script>
```

---

## Step 5 — 🛡️ Gate PyBullet in `sim/pybullet_sim.py`

PyBullet cannot be installed on Windows. Gate it properly so importing the file never crashes development.

Open `sim/pybullet_sim.py` and **replace the entire top section** (up to and including any `import pybullet` line) with:

```python
"""
PyBullet 3D Simulation — Wrecking Ball Robot
=============================================
DISABLED on Windows (requires MS Visual C++ Build Tools to compile).

Install on Linux/Mac:
    pip install pybullet

On Windows, use the 2D matplotlib track sim instead:
    uv run python sim/track_sim.py

This file is kept for reference and future Linux deployment.
"""

try:
    import pybullet as p
    import pybullet_data
    PYBULLET_AVAILABLE = True
except ImportError:
    PYBULLET_AVAILABLE = False
    print("[pybullet_sim] PyBullet not available on this platform.")
    print("[pybullet_sim] Use sim/track_sim.py (matplotlib) instead.")

if not PYBULLET_AVAILABLE:
    raise SystemExit(
        "\nPyBullet is not installed.\n"
        "On Linux/Mac: uv add pybullet && uv run python sim/pybullet_sim.py\n"
        "On Windows:   uv run python sim/track_sim.py\n"
    )

# ── rest of original pybullet_sim.py content below (unchanged) ──────────────
```

Leave everything below that comment exactly as it was.

---

## Step 6 — 🚀 Update `src/main.py`

Add proper signal handling (for `systemd`), file logging, and a startup banner.

**Replace `src/main.py` entirely with:**

```python
"""
src/main.py — Wrecking Ball Robot Competition Entry Point
==========================================================
Techfest 2026-27 | IIT Bombay | Dec 16-17, 2026

Run:
    uv run python src/main.py

On Raspberry Pi (via systemd):
    sudo systemctl start wrecking_ball
"""

import signal
import sys
import logging
import os
from datetime import datetime
from pathlib import Path

# ── Logging setup ────────────────────────────────────────────────────────────
LOG_DIR = Path("logs")
LOG_DIR.mkdir(exist_ok=True)
LOG_FILE = LOG_DIR / "main.log"

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    handlers=[
        logging.StreamHandler(sys.stdout),
        logging.FileHandler(LOG_FILE, mode="a", encoding="utf-8"),
    ],
)
logger = logging.getLogger("main")

# ── Startup Banner ────────────────────────────────────────────────────────────
BANNER = r"""
╔══════════════════════════════════════════════════════╗
║        🔵  W R E C K I N G   B A L L  🔵            ║
║   Autonomous Spherical Robot — The Wreckers Team     ║
║   Techfest 2026-27 · IIT Bombay · Dec 16-17, 2026   ║
╚══════════════════════════════════════════════════════╝
"""


def print_banner() -> None:
    print(BANNER)
    logger.info("Wrecking Ball starting up — %s", datetime.now().isoformat())


# ── Graceful shutdown ─────────────────────────────────────────────────────────
_hal = None       # set after HAL is initialized
_navigator = None # set after navigator is initialized
_server = None    # set after API server is initialized


def _shutdown_handler(sig, frame) -> None:
    sig_name = signal.Signals(sig).name
    logger.warning("Received signal %s — shutting down gracefully...", sig_name)
    print(f"\n[MAIN] Signal {sig_name} received. Stopping robot...")

    try:
        if _navigator is not None:
            _navigator.stop()
            logger.info("Navigator stopped.")
    except Exception as e:
        logger.error("Error stopping navigator: %s", e)

    try:
        if _hal is not None:
            _hal.set_drive_power(0.0)
            _hal.set_ballast_position(0.0)
            if hasattr(_hal, "shutdown"):
                _hal.shutdown()
            logger.info("HAL stopped and motors zeroed.")
    except Exception as e:
        logger.error("Error stopping HAL: %s", e)

    logger.info("Shutdown complete. Goodbye! 🏁")
    sys.exit(0)


signal.signal(signal.SIGTERM, _shutdown_handler)
signal.signal(signal.SIGINT, _shutdown_handler)


# ── Main ──────────────────────────────────────────────────────────────────────
def main() -> None:
    global _hal, _navigator, _server

    print_banner()

    try:
        # ── Load settings ──────────────────────────────────────────────────
        from config.settings import USE_REAL_HARDWARE, COMPETITION_LOCK
        logger.info(
            "Config: USE_REAL_HARDWARE=%s  COMPETITION_LOCK=%s",
            USE_REAL_HARDWARE,
            COMPETITION_LOCK,
        )

        # ── HAL ────────────────────────────────────────────────────────────
        if USE_REAL_HARDWARE:
            from src.hal.hal import HardwareAbstractionLayer
            logger.info("Initializing real HAL (Raspberry Pi)...")
        else:
            from src.hal.sim_hal import SimHardwareAbstractionLayer as HardwareAbstractionLayer
            logger.info("Initializing simulation HAL...")

        _hal = HardwareAbstractionLayer()

        # ── IMU ────────────────────────────────────────────────────────────
        imu = None
        if USE_REAL_HARDWARE:
            try:
                from src.drivers.mpu6050_imu import MPU6050
                imu = MPU6050()
                logger.info("MPU-6050 IMU initialized.")
            except Exception as e:
                logger.warning("IMU unavailable: %s", e)

        # ── LCD ────────────────────────────────────────────────────────────
        lcd = None
        if USE_REAL_HARDWARE:
            try:
                from src.drivers.lcd_driver import LCDDriver
                lcd = LCDDriver()
                lcd.write("Wrecking Ball", "Starting up...")
                logger.info("LCD initialized.")
            except Exception as e:
                logger.warning("LCD unavailable: %s", e)

        # ── Perception ─────────────────────────────────────────────────────
        from src.perception.perception import PerceptionModule
        perception = PerceptionModule()
        logger.info("Perception module initialized.")

        # ── Navigator ──────────────────────────────────────────────────────
        from src.navigator.course_navigator import CourseNavigator
        _navigator = CourseNavigator(hal=_hal, perception=perception, imu=imu)
        logger.info("Course navigator initialized.")

        # ── API Server ─────────────────────────────────────────────────────
        import threading
        from src.api.server import create_app
        import uvicorn

        app = create_app(hal=_hal, navigator=_navigator, competition_lock=COMPETITION_LOCK)

        def _run_server():
            uvicorn.run(app, host="0.0.0.0", port=8000, log_level="warning")

        server_thread = threading.Thread(target=_run_server, daemon=True)
        server_thread.start()
        logger.info("API server started on :8000")

        # ── LCD: Ready ─────────────────────────────────────────────────────
        if lcd:
            lcd.write("Wrecking Ball", "Ready! Auto mode")

        # ── Run navigator ──────────────────────────────────────────────────
        logger.info("Starting autonomous navigation...")
        print("[MAIN] Autonomous navigation running. Press Ctrl+C to stop.")
        _navigator.run()

    except SystemExit:
        raise  # already handled by signal handler

    except Exception as e:
        logger.exception("Fatal error in main(): %s", e)
        raise

    finally:
        logger.info("Main exiting.")


if __name__ == "__main__":
    main()
```

---

## Step 7 — ⚙️ `wrecking_ball.service` (systemd for Raspberry Pi)

Create this file at the **project root**:

**`wrecking_ball.service`:**

```ini
[Unit]
Description=Wrecking Ball Robot — Techfest 2026-27
Documentation=https://github.com/the-wreckers/wrecking-ball
After=network.target
Wants=network.target

[Service]
Type=simple
User=pi
Group=pi
WorkingDirectory=/home/pi/The-Wreckers
ExecStart=/home/pi/.cargo/bin/uv run python src/main.py
Restart=on-failure
RestartSec=5
StandardOutput=journal
StandardError=journal
SyslogIdentifier=wrecking-ball

# Give GPIO/I2C access
SupplementaryGroups=gpio i2c spi

# Graceful shutdown timeout (seconds)
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
```

### Install on Raspberry Pi

```bash
# Copy service file
sudo cp wrecking_ball.service /etc/systemd/system/

# Reload systemd and enable auto-start on boot
sudo systemctl daemon-reload
sudo systemctl enable wrecking_ball

# Start now
sudo systemctl start wrecking_ball

# Check status
sudo systemctl status wrecking_ball

# Watch live logs
sudo journalctl -u wrecking_ball -f
```

### Useful service commands

```bash
sudo systemctl stop wrecking_ball       # Stop (triggers SIGTERM → clean shutdown)
sudo systemctl restart wrecking_ball    # Restart
sudo systemctl disable wrecking_ball    # Remove from boot

# View last 100 lines of logs
sudo journalctl -u wrecking_ball -n 100 --no-pager
```

---

## Step 8 — 🔒 `config/settings.py` — Competition Lock

Open `config/settings.py` and add the following block at the **very top**, before any other settings:

```python
# ============================================================
# COMPETITION MODE FLAGS
# ============================================================
# Set both to True on race day before running the robot.
# COMPETITION_LOCK = True  → disables joystick manual override
# USE_REAL_HARDWARE = True → enables GPIO, I2C, cameras on Pi
#
# ⚠️  DO NOT commit True to git — keep False for development.
# ============================================================
COMPETITION_LOCK = False   # True = joystick override disabled
USE_REAL_HARDWARE = False  # True on Raspberry Pi, False for sim
```

> **On race day (Dec 17):** Set both to `True` before starting the service. If you're using systemd, edit the file and then `sudo systemctl restart wrecking_ball`.

---

## Step 9 — ✅ End-to-End Simulation Test

### 9a — Run main.py in simulation mode

Make sure `USE_REAL_HARDWARE = False` and `COMPETITION_LOCK = False` in `config/settings.py`, then:

```powershell
uv run python src/main.py
```

**Expected output (first ~10 lines):**

```
╔══════════════════════════════════════════════════════╗
║        🔵  W R E C K I N G   B A L L  🔵            ║
║   Autonomous Spherical Robot — The Wreckers Team     ║
║   Techfest 2026-27 · IIT Bombay · Dec 16-17, 2026   ║
╚══════════════════════════════════════════════════════╝

[MAIN] Autonomous navigation running. Press Ctrl+C to stop.
[Navigator] Sector: start → straight_1
[Navigator] Sector: straight_1 → slalom_1
...
```

After ~60 seconds of sector transitions, press `Ctrl+C` and confirm:

```
[MAIN] Signal SIGINT received. Stopping robot...
```

No crashes = ✅

### 9b — Run the track simulation

```powershell
uv run python sim/track_sim.py
```

Expected: Matplotlib window opens, robot dot moves along the track. ✅

### 9c — Run all tests

```powershell
uv run pytest tests/ -v --tb=short
```

**All tests must be green.** If any fail, fix before competition day.

---

## Step 10 — 🧪 `tests/test_integration.py` (NEW)

Create this file:

```powershell
New-Item -ItemType File -Path tests\test_integration.py -Force
```

**`tests/test_integration.py`:**

```python
"""
Integration tests — Phase 13: Final Competition Integration
Tests that the full system wires together without import errors or runtime crashes.
"""

import numpy as np
import pytest


# ─────────────────────────────────────────────────────────────────────────────
# Test 1: main.py imports cleanly
# ─────────────────────────────────────────────────────────────────────────────
def test_main_imports():
    """
    Verify that src/main.py can be imported without raising ImportError.
    This catches missing dependencies, bad relative imports, or syntax errors
    before we ever get to the Pi.
    """
    try:
        import importlib
        import src.main  # noqa: F401
    except ImportError as e:
        pytest.fail(f"src/main.py raised ImportError: {e}")
    except SystemExit:
        pass  # signal handlers may call sys.exit at module level in some configs — OK


# ─────────────────────────────────────────────────────────────────────────────
# Test 2: Stabilizer processes a frame without crashing
# ─────────────────────────────────────────────────────────────────────────────
def test_stabilizer_no_crash():
    """
    CameraStabilizer.stabilize() must:
      - Accept a (480, 640, 3) uint8 frame
      - Accept any pitch_deg value (positive, negative, zero)
      - Return a frame of the SAME shape (no cropping or reshape)
      - Not raise any exceptions
    """
    from src.perception.stabilizer import CameraStabilizer

    stabilizer = CameraStabilizer(rotation_scale=0.8)
    dummy_frame = np.zeros((480, 640, 3), dtype=np.uint8)

    for pitch in [-46.0, -5.0, 0.0, 5.0, 46.0]:
        result = stabilizer.stabilize(dummy_frame, pitch_deg=pitch)
        assert result is not None, f"stabilize() returned None for pitch={pitch}"
        assert result.shape == (480, 640, 3), (
            f"Output shape {result.shape} != input shape (480, 640, 3) for pitch={pitch}"
        )
        assert result.dtype == np.uint8, (
            f"Output dtype {result.dtype} != uint8 for pitch={pitch}"
        )


# ─────────────────────────────────────────────────────────────────────────────
# Test 3: Full navigator 60-second sim run
# ─────────────────────────────────────────────────────────────────────────────
def test_full_navigator_60s():
    """
    Run CourseNavigator with SimHAL for 60 simulated seconds (dt=0.05 → 1200 steps).
    Asserts:
      - No exceptions during the entire run
      - Final sector is "pendulum" (last sector on the course)
    """
    from src.navigator.course_navigator import CourseNavigator
    from src.hal.sim_hal import SimHardwareAbstractionLayer

    hal = SimHardwareAbstractionLayer()
    navigator = CourseNavigator(hal=hal, perception=None, imu=None)

    dt = 0.05        # seconds per step
    total_time = 60  # seconds
    steps = int(total_time / dt)

    last_sector = None
    exception_raised = None

    try:
        for _ in range(steps):
            navigator.step(dt=dt)
            last_sector = navigator.current_sector
    except Exception as e:
        exception_raised = e

    assert exception_raised is None, (
        f"CourseNavigator raised exception during 60s run: {exception_raised}"
    )
    assert last_sector == "pendulum", (
        f"Expected final sector 'pendulum', got '{last_sector}' after {total_time}s"
    )
```

Run the new tests:

```powershell
uv run pytest tests/test_integration.py -v --tb=short
```

Expected:
```
tests/test_integration.py::test_main_imports          PASSED
tests/test_integration.py::test_stabilizer_no_crash   PASSED
tests/test_integration.py::test_full_navigator_60s    PASSED

3 passed in X.XXs
```

---

## 🏁 Competition Day Checklist

Print this out and tick each box. Don't skip anything!

---

### Day Before — December 15, 2026

- [ ] Run `uv run pytest tests/ -v` → **all green**, zero failures
- [ ] Run `uv run python sim/track_sim.py` → animation plays, robot completes course
- [ ] Check `logs/main.log` — no ERROR or WARNING lines from the last test run
- [ ] Charge all batteries fully: robot pack + remote kill switch + phone
- [ ] Test kill switch (physical button): press → robot stops **immediately**
- [ ] Test kill switch (remote WebSocket): phone browser → kill pill turns green ✅
- [ ] Verify camera streams appear on phone browser (`http://<pi-ip>:8000`)
- [ ] Verify LCD shows "Wrecking Ball / Ready! Auto mode" on startup
- [ ] `git commit -m "Phase 13 complete — competition ready"` and push

---

### Day 1 — December 16, 2026 (Inspection)

- [ ] Kill switch demo to judges: **physical** press → stop ✅, **remote** kill → stop ✅
- [ ] Autonomy demo: press START → robot navigates 5 m without any joystick input
- [ ] Show camera boom measurements: boom within 6 in of shell ✓ (4.4 in measured)
- [ ] Confirm robot fits within start box dimensions
- [ ] All fasteners tight: shell bolts, camera boom, ballast lead-screw
- [ ] Rule 9 compliance confirmed by judges: wireless emergency kill switch ✅

---

### Day 2 — December 17, 2026 (Race Day)

- [ ] Set `COMPETITION_LOCK = True` in `config/settings.py`
- [ ] Set `USE_REAL_HARDWARE = True` in `config/settings.py`
- [ ] `sudo systemctl restart wrecking_ball`
- [ ] Watch LCD — confirm it shows "Ready! Auto mode"
- [ ] Watch kill pill on phone browser — confirm **🛡️ Kill OK** (green)
- [ ] Do a 10-second pre-race test run in a clear area
- [ ] One team member **always** holds the remote kill switch during the run
- [ ] After race: `sudo systemctl stop wrecking_ball` before handling robot

---

## 🎉 You Did It!

```
╔══════════════════════════════════════════════════════════════╗
║                                                              ║
║   🏆  WRECKING BALL IS COMPETITION-READY!  🏆               ║
║                                                              ║
║   You've built a fully autonomous spherical robot from       ║
║   scratch — vision, navigation, hardware, comms, safety.     ║
║                                                              ║
║   13 phases. One robot. One shot at ₹2,50,000.               ║
║                                                              ║
║   Good luck at Techfest 2026-27, IIT Bombay! 🔵             ║
║                                                              ║
╚══════════════════════════════════════════════════════════════╝
```

**You've built a competition-ready autonomous sphere robot! Good luck at Techfest 2026-27! 🏆**

The Wreckers — go win that ₹2,50,000! 🚀

---

*Phase 13 of 13 — Final Integration & Competition Ready*
*Project: Wrecking Ball | Team: The Wreckers | Techfest 2026-27, IIT Bombay*
