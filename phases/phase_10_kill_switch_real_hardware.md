# ⚡ Phase 10 — Kill Switch (Remote + Physical) + Real Hardware Drivers

> **Stop after this phase and tell me "Phase 10 done!" when finished!**

---

## 🎯 Goal

Three deliverables this phase:

**A — Kill Switch (Competition Required!):**
- **Physical kill switch:** A button wired to the Pi's GPIO that cuts all motors instantly
- **Remote kill switch:** A WebSocket command from your phone that stops everything — fulfils the competition's Rule 9 "wireless emergency kill switch"

**B — LCD Display Driver:**
- Wire your LCD (16×2 I²C) to show mode + battery

**C — Real Motor Driver (pigpio):**
- Implement `set_motor_speeds()` in `RealDriver` using `pigpio` PWM

> [!IMPORTANT]
> **Rule 9 (Competition Rules):** "Every robot must have an operational wireless emergency kill switch that can immediately stop all motor actuation during a run."
> This is inspected on **Day 1 (December 16)** before you are allowed to run.

---

## 🏗️ Architecture After Phase 10

```
                    PHYSICAL KILL SWITCH
                    GPIO pin 21 (BCM)
                    └─ pulled HIGH (button press = LOW)
                           │
                           ▼
                    KillSwitchMonitor  ← NEW
                    (background thread)
                           │ calls
                           ▼
                    safety.emergency_stop()
                           │
                    also triggered by
                           │
                    WS /ws/kill  ← NEW WebSocket endpoint
                    (phone STOP button also hits this)
                           │
                    ┌──────▼───────────────────────┐
                    │      SafetyLayer              │
                    │  motors → 0.0, 0.0, 0.0      │
                    └──────────────────────────────┘
                           │
              ┌────────────┼──────────────┐
              │            │              │
         wheel_B       wheel_L        wheel_R
         pigpio PWM   pigpio PWM    pigpio PWM
         (Phase 10)   (Phase 10)    (Phase 10)
```

---

## 🛠️ New Files This Phase

```
The-Wreckers/
├── src/
│   ├── kill_switch/
│   │   ├── __init__.py              ← empty
│   │   └── kill_switch_monitor.py   ← GPIO + remote kill switch
│   └── drivers/
│       ├── real_driver.py           ← EDIT: implement motors + LCD
│       └── lcd_driver.py            ← NEW: I2C LCD 16x2 driver
├── src/api/
│   └── server.py                    ← EDIT: add /ws/kill endpoint
├── config/
│   └── settings.py                  ← EDIT: add GPIO pin constants
└── tests/
    └── test_kill_switch.py          ← 4 tests
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Install Dependencies

```bash
uv add RPLCD smbus2
```

> [!NOTE]
> `pigpio` (for real motors) must be installed on the **Raspberry Pi** only — do NOT add it to `pyproject.toml` on Windows as it won't build. When you're on the Pi, run `sudo apt install pigpio python3-pigpio` and `sudo pigpiod` to start the daemon.

- `RPLCD` — Python library for I²C LCD displays (16×2, HD44780 controller)
- `smbus2` — already installed (I²C bus, also used by MPU-6050)

Verify on Pi:
```bash
uv run python -c "from RPLCD.i2c import CharLCD; print('LCD lib ready')"
```

---

### Step 2 — Add Kill Switch Constants to `config/settings.py`

Add at the bottom of `config/settings.py`:

```python
# ── Kill switch ────────────────────────────────────────────────────────────────
KILL_SWITCH_GPIO_PIN   = 21     # BCM pin number for physical kill switch button
                                 # Wire: Pi Pin 40 (GPIO21) → button → GND
                                 # Internal pull-up enabled — press = LOW = kill

# ── LCD Display (I2C 16x2) ────────────────────────────────────────────────────
LCD_I2C_ADDR    = 0x27   # common PCF8574 backpack address (try 0x3F if 0x27 fails)
LCD_I2C_BUS     = 1      # same bus as MPU-6050
LCD_COLS        = 16
LCD_ROWS        = 2

# ── Motor PWM pins (BCM numbering) ────────────────────────────────────────────
# Change these to match your actual wiring!
MOTOR_B_PWM_PIN = 12   # Wheel B (back)   — GPIO12 / PWM0
MOTOR_B_DIR_PIN = 16   # direction pin for motor B
MOTOR_L_PWM_PIN = 13   # Wheel L (front-left)  — GPIO13 / PWM1
MOTOR_L_DIR_PIN = 20
MOTOR_R_PWM_PIN = 18   # Wheel R (front-right) — GPIO18 / PWM0
MOTOR_R_DIR_PIN = 25
PWM_FREQUENCY   = 1000  # Hz
```

---

### Step 3 — Create `src/kill_switch/__init__.py`

Empty file.

---

### Step 4 — Create `src/kill_switch/kill_switch_monitor.py`

```python
import threading
import logging
import time

log = logging.getLogger(__name__)

try:
    import RPi.GPIO as GPIO
    _GPIO_AVAILABLE = True
except ImportError:
    _GPIO_AVAILABLE = False
    log.warning("[KILL] RPi.GPIO not available — physical kill switch disabled (PC mode)")

from config.settings import KILL_SWITCH_GPIO_PIN


class KillSwitchMonitor:
    """
    Monitors two kill switch sources and fires safety.emergency_stop() on either:

    1. PHYSICAL: GPIO pin goes LOW (button pressed, normally-open wired to GND)
    2. REMOTE:   call monitor.trigger_remote() from WebSocket handler

    Usage:
        monitor = KillSwitchMonitor(safety)
        monitor.start()      # call once at startup
        ...
        monitor.stop()       # call at shutdown
    """

    def __init__(self, safety):
        self.safety   = safety
        self._running = False
        self._thread  = None
        self._killed  = False   # latch — once killed, stays killed until reset

    def start(self) -> None:
        """Start the background GPIO polling thread."""
        if _GPIO_AVAILABLE:
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(KILL_SWITCH_GPIO_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
            # Edge detection: fire immediately when button is pressed (falling edge)
            GPIO.add_event_detect(
                KILL_SWITCH_GPIO_PIN,
                GPIO.FALLING,
                callback=self._gpio_callback,
                bouncetime=200,   # debounce: ignore bounces within 200 ms
            )
            log.info("[KILL] Physical kill switch armed on GPIO %d", KILL_SWITCH_GPIO_PIN)
        else:
            log.info("[KILL] Physical kill switch skipped (no RPi.GPIO)")

        self._running = True
        self._thread  = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop monitoring and clean up GPIO."""
        self._running = False
        if _GPIO_AVAILABLE:
            GPIO.cleanup(KILL_SWITCH_GPIO_PIN)

    def trigger_remote(self) -> None:
        """
        Called by the WebSocket handler when the phone sends a kill command.
        This is the wireless kill switch required by competition Rule 9.
        """
        if not self._killed:
            log.warning("[KILL] REMOTE KILL SWITCH TRIGGERED")
            self._fire()

    def reset(self) -> None:
        """
        Re-arm after a kill. Only call this between runs — never during.
        Also resets the safety layer fault.
        """
        self._killed = False
        self.safety.reset()
        log.info("[KILL] Kill switch reset — ready for next run.")

    @property
    def is_killed(self) -> bool:
        return self._killed

    def _gpio_callback(self, channel: int) -> None:
        """Called by RPi.GPIO on the falling edge of the kill switch pin."""
        if not self._killed:
            log.warning("[KILL] PHYSICAL KILL SWITCH PRESSED (GPIO %d)", channel)
            self._fire()

    def _fire(self) -> None:
        """Stop all motors and latch the kill state."""
        self._killed = True
        self.safety.emergency_stop()
        log.warning("[KILL] ⚠️  ALL MOTORS STOPPED — kill switch active")

    def _watchdog_loop(self) -> None:
        """
        Fallback polling loop (in case GPIO edge detection misses something).
        Checks every 100 ms. Edge detection already handles fast response.
        """
        while self._running:
            if _GPIO_AVAILABLE and not self._killed:
                pin_state = GPIO.input(KILL_SWITCH_GPIO_PIN)
                if pin_state == GPIO.LOW:
                    log.warning("[KILL] Physical kill switch detected via polling")
                    self._fire()
            time.sleep(0.1)
```

---

### Step 5 — Add `/ws/kill` to `src/api/server.py`

Add these imports at the top:
```python
from src.kill_switch.kill_switch_monitor import KillSwitchMonitor
```

After `build_action_registry(...)`, add:
```python
# Kill switch monitor (physical GPIO + remote WebSocket)
_kill_monitor = KillSwitchMonitor(_safety)
_kill_monitor.start()
```

Add this new endpoint (before `def start()`):
```python
@app.websocket("/ws/kill")
async def ws_kill(websocket: WebSocket):
    """
    Remote wireless kill switch endpoint — required by competition Rule 9.

    Phone connects here with a persistent WebSocket.
    Sending ANY message triggers an immediate emergency stop.
    The connection stays open so the phone always has a live kill channel.
    """
    await websocket.accept()
    log.warning("[WS-KILL] Remote kill switch connected.")
    try:
        while True:
            msg = await websocket.receive_text()
            log.warning("[WS-KILL] Kill command received: %s", msg)
            _kill_monitor.trigger_remote()
            await websocket.send_text(json.dumps({"killed": True}))
    except WebSocketDisconnect:
        log.warning("[WS-KILL] Remote kill switch disconnected.")
    except Exception as exc:
        log.error("[WS-KILL] Error: %s", exc)
```

---

### Step 6 — Add Kill Button to `web/index.html`

The existing ⛔ STOP button already calls `/mode SAFE_PARK`. Now also connect it to `/ws/kill`.

Add this JavaScript in the `<script>` block after `connectJarvis()`:

```javascript
// ── Remote Kill Switch WebSocket ───────────────────────────────────────────
let killWs = null;

function connectKill() {
    killWs = new WebSocket(`ws://${WS_HOST}/ws/kill`);
    killWs.onopen  = () => console.log("[KILL] Kill switch connected");
    killWs.onclose = () => setTimeout(connectKill, 1000);  // reconnect fast
    killWs.onerror = () => killWs.close();
}

// Override the STOP button to also fire the kill WebSocket
const originalStopHandler = stopBtn.onclick;
stopBtn.addEventListener("click", () => {
    // Send kill via WebSocket (immediate, no HTTP round-trip)
    if (killWs && killWs.readyState === WebSocket.OPEN) {
        killWs.send(JSON.stringify({ kill: true }));
    }
});

connectKill();
```

> [!IMPORTANT]
> The kill WebSocket is a **persistent connection** opened when the page loads. It stays open the whole time. When the judge asks for a kill switch demo, just press the ⛔ STOP button — it fires instantly over WebSocket.

---

### Step 7 — Create `src/drivers/lcd_driver.py`

```python
import logging

log = logging.getLogger(__name__)

try:
    from RPLCD.i2c import CharLCD
    _LCD_AVAILABLE = True
except ImportError:
    _LCD_AVAILABLE = False

from config.settings import LCD_I2C_ADDR, LCD_I2C_BUS, LCD_COLS, LCD_ROWS


class LcdDriver:
    """
    Driver for a 16×2 I²C LCD (HD44780 + PCF8574 backpack).

    On the Raspberry Pi:
        SDA → Pi Pin 3  (GPIO2)
        SCL → Pi Pin 5  (GPIO3)
        VCC → Pi Pin 2  (5V)
        GND → Pi Pin 6  (GND)

    Find your I2C address: sudo i2cdetect -y 1
    Common: 0x27 (most modules) or 0x3F (some clones)
    """

    def __init__(self):
        if not _LCD_AVAILABLE:
            log.warning("[LCD] RPLCD not installed — LCD output disabled")
            self._lcd = None
            return
        try:
            self._lcd = CharLCD(
                i2c_expander="PCF8574",
                address=LCD_I2C_ADDR,
                port=LCD_I2C_BUS,
                cols=LCD_COLS,
                rows=LCD_ROWS,
                dotsize=8,
            )
            self._lcd.clear()
            self._lcd.write_string("Wrecking Ball")
            log.info("[LCD] Ready on I2C addr 0x%02X bus %d", LCD_I2C_ADDR, LCD_I2C_BUS)
        except Exception as exc:
            log.error("[LCD] Init failed: %s", exc)
            self._lcd = None

    def show(self, mode: str, battery_v: float) -> None:
        """
        Display mode on line 1, battery voltage on line 2.

        Line 1: "Mode: NORMAL   "
        Line 2: "Batt: 11.4V    "
        """
        if self._lcd is None:
            # Fallback: print to terminal (SimDriver / no hardware)
            print(f"[LCD] Mode:{mode:<10} Batt:{battery_v:.1f}V")
            return
        try:
            self._lcd.cursor_pos = (0, 0)
            self._lcd.write_string(f"Mode:{mode:<11}"[:16])
            self._lcd.cursor_pos = (1, 0)
            self._lcd.write_string(f"Batt:{battery_v:.1f}V       "[:16])
        except Exception as exc:
            log.error("[LCD] Write failed: %s", exc)

    def clear(self) -> None:
        if self._lcd is not None:
            try:
                self._lcd.clear()
            except Exception:
                pass

    def close(self) -> None:
        self.clear()
```

---

### Step 8 — Update `src/drivers/real_driver.py`

Replace the whole file with this complete version that wires motors + LCD:

```python
import logging
from src.hal.interface import HardwareInterface
from src.drivers.mpu6050_imu import MPU6050Imu
from src.drivers.lcd_driver import LcdDriver
from config.settings import (
    MPU6050_I2C_ADDR, MPU6050_I2C_BUS,
    MOTOR_B_PWM_PIN, MOTOR_B_DIR_PIN,
    MOTOR_L_PWM_PIN, MOTOR_L_DIR_PIN,
    MOTOR_R_PWM_PIN, MOTOR_R_DIR_PIN,
    PWM_FREQUENCY,
)
import numpy as np

log = logging.getLogger(__name__)

try:
    import pigpio
    _PIGPIO_AVAILABLE = True
except ImportError:
    _PIGPIO_AVAILABLE = False
    log.warning("[REAL] pigpio not available — motors disabled (install on Pi: sudo apt install pigpio)")


class RealDriver(HardwareInterface):
    """
    Full hardware driver for the Raspberry Pi robot.
    - Motors:  3× pigpio PWM (wheel B, L, R)
    - IMU:     MPU-6050 I²C (roll, pitch, yaw, accel)
    - Camera:  picamera2 (Phase 10 — stub for now)
    - Display: I²C 16×2 LCD (RPLCD)
    """

    def __init__(self):
        # ── IMU ──────────────────────────────────────────────────────────────
        self._imu = MPU6050Imu(bus_num=MPU6050_I2C_BUS, addr=MPU6050_I2C_ADDR)
        self._imu.calibrate()

        # ── LCD ──────────────────────────────────────────────────────────────
        self._lcd = LcdDriver()

        # ── Motors via pigpio ─────────────────────────────────────────────────
        if _PIGPIO_AVAILABLE:
            self._pi = pigpio.pi()
            if not self._pi.connected:
                raise RuntimeError(
                    "pigpio daemon not running! Run: sudo pigpiod"
                )
            # Set up PWM and direction pins for each wheel
            for pwm_pin, dir_pin in [
                (MOTOR_B_PWM_PIN, MOTOR_B_DIR_PIN),
                (MOTOR_L_PWM_PIN, MOTOR_L_DIR_PIN),
                (MOTOR_R_PWM_PIN, MOTOR_R_DIR_PIN),
            ]:
                self._pi.set_PWM_frequency(pwm_pin, PWM_FREQUENCY)
                self._pi.set_mode(dir_pin, pigpio.OUTPUT)
            log.info("[REAL] pigpio motor driver ready.")
        else:
            self._pi = None

        log.info("[REAL] RealDriver initialised.")

    def set_motor_speeds(self, wheel_b: float, wheel_l: float, wheel_r: float) -> None:
        """
        Set each wheel motor speed.
        Input: -1.0 to +1.0 (sign = direction, magnitude = duty cycle)
        """
        if self._pi is None:
            log.debug("[REAL] Motors skipped (pigpio not available)")
            return

        for speed, pwm_pin, dir_pin in [
            (wheel_b, MOTOR_B_PWM_PIN, MOTOR_B_DIR_PIN),
            (wheel_l, MOTOR_L_PWM_PIN, MOTOR_L_DIR_PIN),
            (wheel_r, MOTOR_R_PWM_PIN, MOTOR_R_DIR_PIN),
        ]:
            speed   = max(-1.0, min(1.0, speed))
            forward = speed >= 0
            duty    = int(abs(speed) * 255)       # pigpio duty cycle: 0–255

            self._pi.write(dir_pin, 1 if forward else 0)
            self._pi.set_PWM_dutycycle(pwm_pin, duty)

    def read_imu(self) -> dict:
        return self._imu.read()

    def get_camera_frame(self) -> np.ndarray | None:
        # TODO Phase 10 extension: implement picamera2
        # from picamera2 import Picamera2
        # frame = self._cam.capture_array()
        # return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        raise NotImplementedError("Camera not wired yet — add picamera2 code here")

    def update_display(self, mode: str, battery_v: float) -> None:
        self._lcd.show(mode, battery_v)

    def shutdown(self) -> None:
        # Stop all motors
        self.set_motor_speeds(0.0, 0.0, 0.0)
        if self._pi is not None:
            self._pi.stop()
        self._lcd.close()
        self._imu.close()
        log.info("[REAL] RealDriver shut down cleanly.")
```

---

### Step 9 — Wire the Kill Switch on the Pi

**Physical wiring:**
```
Pi Pin 40  (GPIO21)  ──── [Button leg 1]
Pi Pin 39  (GND)     ──── [Button leg 2]
```
The internal pull-up means: **not pressed = HIGH (3.3V), pressed = LOW (0V) → kill fires.**

**Test the button on the Pi:**
```bash
uv run python -c "
import RPi.GPIO as GPIO, time
GPIO.setmode(GPIO.BCM)
GPIO.setup(21, GPIO.IN, pull_up_down=GPIO.PUD_UP)
print('Press the kill switch button...')
while True:
    state = GPIO.input(21)
    print('PIN 21 =', state)
    time.sleep(0.2)
"
```
Expected: prints `1` normally, prints `0` when button is held.

---

### Step 10 — Create `tests/test_kill_switch.py`

```python
import pytest
from unittest.mock import MagicMock, patch


@pytest.fixture
def mock_safety():
    s = MagicMock()
    s.emergency_stop = MagicMock()
    s.reset = MagicMock()
    return s


@pytest.fixture
def monitor(mock_safety):
    with patch("src.kill_switch.kill_switch_monitor._GPIO_AVAILABLE", False):
        from src.kill_switch.kill_switch_monitor import KillSwitchMonitor
        m = KillSwitchMonitor(mock_safety)
        m.start()
        yield m
        m.stop()


# ── 1. Remote trigger calls emergency_stop ────────────────────────────────────
def test_remote_trigger_calls_emergency_stop(monitor, mock_safety):
    monitor.trigger_remote()
    mock_safety.emergency_stop.assert_called_once()


# ── 2. Kill latches (second trigger does NOT call emergency_stop again) ────────
def test_kill_latches(monitor, mock_safety):
    monitor.trigger_remote()
    monitor.trigger_remote()   # second call should be ignored
    assert mock_safety.emergency_stop.call_count == 1


# ── 3. Reset allows re-arm ────────────────────────────────────────────────────
def test_reset_allows_rearm(monitor, mock_safety):
    monitor.trigger_remote()
    assert monitor.is_killed is True
    monitor.reset()
    assert monitor.is_killed is False
    monitor.trigger_remote()   # should fire again after reset
    assert mock_safety.emergency_stop.call_count == 2


# ── 4. is_killed starts False ─────────────────────────────────────────────────
def test_initial_state_not_killed(monitor):
    assert monitor.is_killed is False
```

Run tests:
```bash
uv run pytest tests/test_kill_switch.py -v
```

---

## 📁 Files Changed

| File | Action |
|------|--------|
| `config/settings.py` | EDIT — GPIO pin, LCD, motor PWM constants |
| `src/kill_switch/__init__.py` | CREATE — empty |
| `src/kill_switch/kill_switch_monitor.py` | CREATE — physical GPIO + remote kill |
| `src/drivers/lcd_driver.py` | CREATE — RPLCD 16×2 I²C LCD driver |
| `src/drivers/real_driver.py` | REWRITE — motors (pigpio) + LCD + IMU all wired |
| `src/api/server.py` | EDIT — `/ws/kill` endpoint + kill monitor startup |
| `web/index.html` | EDIT — kill WebSocket connection in JS |
| `tests/test_kill_switch.py` | CREATE — 4 tests |

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| `pigpio.pi().connected` returns False | Run `sudo pigpiod` first on the Pi |
| LCD shows garbled characters | Wrong I2C address. Run `sudo i2cdetect -y 1` to find the actual address. Try `0x3F` if `0x27` fails |
| Physical kill button does nothing | Check wiring: GPIO21 → one leg, GND → other leg. Test with the Python snippet in Step 9 |
| `RPi.GPIO not found` on Windows | Expected. Physical kill switch only works on the Pi. Tests mock `_GPIO_AVAILABLE = False` |
| Motor spins backward | Swap the DIR pin logic: change `1 if forward else 0` to `0 if forward else 1` for that wheel |
| Motor doesn't spin at all | Check `sudo pigpiod` is running AND the PWM frequency is supported by your ESC/driver |
| Kill WS disconnects and doesn't reconnect | The JS reconnects every 1 second. Check the server is running |

---

## ✅ Success Checklist

- [ ] `uv add RPLCD` succeeds
- [ ] Kill switch constants added to `config/settings.py`
- [ ] `src/kill_switch/kill_switch_monitor.py` created
- [ ] `src/drivers/lcd_driver.py` created
- [ ] `src/drivers/real_driver.py` rewritten — motors + LCD + IMU
- [ ] `src/api/server.py` updated — `/ws/kill` endpoint + monitor started
- [ ] `web/index.html` updated — kill WebSocket JS added
- [ ] `uv run pytest tests/test_kill_switch.py -v` → 4 tests pass
- [ ] Server starts: `uv run python -m src.api.server` → no errors
- [ ] Phone app STOP button triggers kill WebSocket message
- [ ] *(On Pi only)* Physical button press prints `[KILL] PHYSICAL KILL SWITCH PRESSED`

---

## 🎉 Phase 10 Complete!

Your robot now meets all competition hardware requirements:
- ✅ Wireless emergency kill switch (WebSocket `/ws/kill`)
- ✅ Physical kill switch (GPIO21 button)
- ✅ LCD showing mode + battery
- ✅ Real motor driver via pigpio

---

## 👀 What's Left — Phase 11: PyBullet Alternative (Matplotlib 3D)

Since PyBullet won't install on Windows, Phase 11 uses **Matplotlib** to create a lightweight 3D simulation of the sphere on the track — no C++ compiler needed. It will show the sphere position, orientation, and cone avoidance paths in real time. Perfect for the **November 15 Simulation Audit** demo.

```bash
uv add matplotlib   # already installed if you did imu_visualizer
```

The sim will show:
- Top-down 2D track map (75 m × 3 m corridor, cones on edges)
- Sphere position moving along the track
- Cone detection markers
- Live roll/pitch/yaw angles as a 3D box (from imu_visualizer.py)

No C++ needed. Pure Python. ✅

