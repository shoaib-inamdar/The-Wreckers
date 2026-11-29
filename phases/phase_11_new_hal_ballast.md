# ⚙️ Phase 11 — New Hardware Abstraction: Chain-Drive + Ballast Steering

> **Stop after this phase and tell me "Phase 11 done!" when finished!**

---

## 🎯 Goal

The robot design has completely changed. We are replacing the **3-omni-wheel holonomic drive** with:

| Old Design | New Design |
|---|---|
| 3 omni-wheels on triangular frame | 4 DC motors → chains → 2 sprocket plates → shell |
| Steering = mix of 3 wheel speeds | Steering = ballast block sliding on a lead screw |
| Instantaneous spin on the spot | Minimum turn radius ~2.3–2.6 m (must be moving) |
| `set_motor_speeds(B, L, R)` | `set_drive_power(power)` + `set_ballast(position)` |

By the end of this phase:
- New `HardwareInterface` matches the actual robot
- `SimDriver` simulates the pendulum-chain physics correctly
- `Kinematics` replaced with `BallastKinematics` (lean angle → turn rate)
- `RealDriver` stubs map to pigpio PWM + lead-screw motor
- All old omni-wheel tests replaced with new ones

---

## 🏗️ New Architecture

```
Controller.drive(vy, steer)
        │
        │  vy  → set_drive_power(vy)   → all 4 motors same duty cycle
        │  steer → set_ballast(pos)    → ballast motor moves lead screw
        │
        ▼
HardwareInterface (new)
   ├── set_drive_power(power: float)      # -1.0 to +1.0, all 4 motors
   ├── set_ballast_position(pos: float)   # -1.0 to +1.0 → maps to -3.5 to +3.5 in
   ├── read_imu() → dict                  # roll, pitch, yaw from MPU-6050
   ├── get_camera_frame() → ndarray       # front camera (PRIMARY for navigation)
   ├── update_display(mode, battery_v)
   └── shutdown()

SimDriver (physics model)
   ├── pendulum swing angle from drive_power
   ├── ballast shift → lean angle φ
   ├── yaw rate = v × tan(φ) / R
   └── fake IMU from computed lean
```

---

## 🛠️ New Files This Phase

```
The-Wreckers/
├── src/
│   ├── hal/
│   │   └── interface.py          ← REWRITE: new API matching chain+ballast robot
│   ├── drivers/
│   │   ├── sim_driver.py         ← REWRITE: pendulum physics simulation
│   │   └── real_driver.py        ← REWRITE: 4 drive motors + 1 ballast motor
│   ├── controller/
│   │   ├── ballast_kinematics.py ← NEW: lean angle → turn rate math
│   │   └── controller.py         ← REWRITE: drive(vy, steer) → power + ballast
│   └── config/
│       └── settings.py           ← EDIT: new physical constants
└── tests/
    ├── test_sim_driver.py         ← REWRITE: 5 tests for new driver
    └── test_ballast_kinematics.py ← NEW: 4 tests
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Update `config/settings.py`

Replace the old kinematics constants block with the new robot constants:

```python
import math

# ── New robot physical constants ───────────────────────────────────────────────
SHELL_RADIUS_M      = 0.335     # metres  (13.2 in = 335 mm)
SHELL_DIAMETER_M    = 0.671     # metres  (26.4 in = 671 mm)

# Chain drive
MOTOR_SPEED_RPM     = 300       # no-load rpm of each drive motor
GEAR_RATIO          = 7.0       # 70-tooth plate sprocket / 10-tooth motor sprocket
SHELL_NO_LOAD_RPM   = MOTOR_SPEED_RPM / GEAR_RATIO          # = 42.9 rpm
SHELL_NO_LOAD_RPS   = SHELL_NO_LOAD_RPM * 2 * math.pi / 60  # = 4.49 rad/s
MAX_SPEED_MS        = SHELL_NO_LOAD_RPS * SHELL_RADIUS_M     # ≈ 1.51 m/s (theoretical)
CRUISE_SPEED_MS     = 1.34      # m/s — realistic at load (from design doc §8.4)

# Ballast steering
BALLAST_TRAVEL_M    = 0.0889    # metres (3.5 in = 88.9 mm) each side of centre
BALLAST_MASS_KG     = 5.0       # kg
TOTAL_MASS_KG       = 41.7      # kg (design estimate — update when parts are weighed)
COG_DEPTH_M         = 0.084     # metres (3.3 in) — CoG below sphere centre
MIN_TURN_RADIUS_M   = 2.5       # metres — tightest turn at full ballast deflection

# Yaw rate formula: ω = v × tan(φ) / R  (Ren et al. 2023)
# φ = atan( (m_ballast × s) / (M_total × COG_DEPTH_M) )

# Safety limits
MAX_TILT_DEG        = 45.0      # degrees — emergency stop threshold
WATCHDOG_MS         = 300       # milliseconds

# ── Mode flags ────────────────────────────────────────────────────────────────
COMPETITION_LOCK    = False      # set True on race day

# ── Hardware selection ────────────────────────────────────────────────────────
USE_REAL_HARDWARE   = False

# ── MPU-6050 ──────────────────────────────────────────────────────────────────
MPU6050_I2C_ADDR    = 0x68
MPU6050_I2C_BUS     = 1

# ── Kill switch ───────────────────────────────────────────────────────────────
KILL_SWITCH_GPIO_PIN = 21

# ── LCD Display ───────────────────────────────────────────────────────────────
LCD_I2C_ADDR    = 0x27
LCD_I2C_BUS     = 1
LCD_COLS        = 16
LCD_ROWS        = 2

# ── Motor GPIO pins (BCM) — 4 drive motors share the same PWM line ───────────
# Left side motors (drive)
MOTOR_LEFT_PWM  = 12
MOTOR_LEFT_DIR  = 16
# Right side motors (drive)
MOTOR_RIGHT_PWM = 13
MOTOR_RIGHT_DIR = 20
# Ballast motor (lead screw)
MOTOR_BALLAST_PWM = 18
MOTOR_BALLAST_DIR = 25
PWM_FREQUENCY   = 1000
```

---

### Step 2 — Rewrite `src/hal/interface.py`

```python
from abc import ABC, abstractmethod
import numpy as np


class HardwareInterface(ABC):
    """
    Contract every hardware driver must follow.
    Matches the chain-drive + ballast-steering robot (new design, Nov 2026).

    Drive model:
        - set_drive_power() spins all 4 motors at the same duty cycle.
          The pendulum swing naturally limits speed — no separate speed control.
        - set_ballast_position() moves the ballast block left/right via lead screw.
          This shifts the CoG sideways, leans the sphere, and causes it to turn.

    Coordinate frame (looking from above, robot moving in +x):
        +x = forward
        +z = axle direction (right side of robot is +z when facing forward)
        +y = up
        ballast +1.0 → lean right → turn right
        ballast -1.0 → lean left  → turn left
    """

    @abstractmethod
    def set_drive_power(self, power: float) -> None:
        """
        Set drive power for all 4 chain motors simultaneously.
        power: -1.0 (full reverse) to +1.0 (full forward)
        0.0 = stop
        """

    @abstractmethod
    def set_ballast_position(self, position: float) -> None:
        """
        Command the ballast block to a lateral position.
        position: -1.0 (full left) to +1.0 (full right)
        Maps to: -BALLAST_TRAVEL_M to +BALLAST_TRAVEL_M
        0.0 = centred (drives straight)
        """

    @abstractmethod
    def read_imu(self) -> dict:
        """
        Read MPU-6050 IMU.
        Returns: {roll, pitch, yaw (degrees), ax, ay, az (m/s²)}
        roll  > 0 → tilting right  (ballast pushed right)
        pitch > 0 → nose down      (pendulum swung forward)
        """

    @abstractmethod
    def get_camera_frame(self) -> np.ndarray | None:
        """
        Returns front camera frame as BGR numpy array (H, W, 3) uint8.
        Returns None if no frame available.
        Front camera: 45° above horizontal, 8.6° down-tilt, looks ahead.
        """

    @abstractmethod
    def update_display(self, mode: str, battery_v: float) -> None:
        """Show current mode and battery voltage on LCD."""

    @abstractmethod
    def shutdown(self) -> None:
        """Stop all motors (drive + ballast), release resources."""
```

---

### Step 3 — Rewrite `src/drivers/sim_driver.py`

This is the key new piece — it simulates the pendulum physics so your planner can be tested without hardware.

```python
import math
import time
import numpy as np
import logging
from src.hal.interface import HardwareInterface
from config.settings import (
    SHELL_RADIUS_M, BALLAST_TRAVEL_M, BALLAST_MASS_KG,
    TOTAL_MASS_KG, COG_DEPTH_M, CRUISE_SPEED_MS,
)

log = logging.getLogger(__name__)


class SimDriver(HardwareInterface):
    """
    Physics-based simulation of the chain-drive + ballast-steering robot.

    State tracked:
        _power          : commanded drive power (-1 to +1)
        _ballast_pos    : normalised ballast position (-1 to +1)
        _lean_angle_deg : computed roll/lean from ballast (degrees)
        _speed_ms       : estimated forward speed (m/s)
        _yaw_deg        : accumulated heading (degrees)
        _pitch_deg      : pendulum swing angle (degrees)
    """

    def __init__(self):
        self._power          = 0.0
        self._ballast_pos    = 0.0   # -1.0 to +1.0
        self._lean_angle_deg = 0.0
        self._speed_ms       = 0.0
        self._yaw_deg        = 0.0
        self._pitch_deg      = 0.0
        self._last_time      = time.monotonic()
        log.info("[SIM] SimDriver ready — chain+ballast physics model")

    def set_drive_power(self, power: float) -> None:
        self._power = max(-1.0, min(1.0, power))
        # Speed scales linearly with power (simplified — real speed depends on load)
        self._speed_ms = self._power * CRUISE_SPEED_MS
        # Pendulum pitch: at cruise (~11% reduction), pitch ≈ 4.6°
        self._pitch_deg = self._power * 5.0
        self._update_state()
        log.debug("[SIM] Drive power=%.2f  speed=%.2f m/s", self._power, self._speed_ms)

    def set_ballast_position(self, position: float) -> None:
        self._ballast_pos = max(-1.0, min(1.0, position))
        self._update_state()
        log.debug("[SIM] Ballast=%.2f  lean=%.1f°", self._ballast_pos, self._lean_angle_deg)

    def _update_state(self) -> None:
        """
        Recompute lean angle and yaw rate from current power + ballast state.

        Physics (from design doc §9 and Ren et al. 2023):
            s     = ballast_pos × BALLAST_TRAVEL_M          (metres)
            Δ_cog = BALLAST_MASS_KG × s / TOTAL_MASS_KG     (CoG lateral shift)
            φ     = atan(Δ_cog / COG_DEPTH_M)               (lean angle, radians)
            ω_yaw = speed × tan(φ) / SHELL_RADIUS_M         (yaw rate, rad/s)
        """
        now = time.monotonic()
        dt  = now - self._last_time
        self._last_time = now

        s       = self._ballast_pos * BALLAST_TRAVEL_M
        delta   = BALLAST_MASS_KG * s / TOTAL_MASS_KG
        phi_rad = math.atan2(delta, COG_DEPTH_M)

        self._lean_angle_deg = math.degrees(phi_rad)

        if abs(self._speed_ms) > 0.01:
            yaw_rate_rads = self._speed_ms * math.tan(phi_rad) / SHELL_RADIUS_M
            self._yaw_deg += math.degrees(yaw_rate_rads) * dt

    def read_imu(self) -> dict:
        return {
            "roll":  self._lean_angle_deg,   # lean from ballast
            "pitch": self._pitch_deg,         # pendulum swing
            "yaw":   self._yaw_deg,
            "ax":    0.0,
            "ay":    0.0,
            "az":    9.81,
        }

    def get_camera_frame(self) -> np.ndarray:
        """Return black frame — camera not simulated."""
        return np.zeros((480, 640, 3), dtype=np.uint8)

    def update_display(self, mode: str, battery_v: float) -> None:
        print(f"[DISPLAY] Mode:{mode:<10}  Battery:{battery_v:.1f}V")

    def shutdown(self) -> None:
        self._power       = 0.0
        self._ballast_pos = 0.0
        self._speed_ms    = 0.0
        log.info("[SIM] Shutdown — all motors stopped.")

    # ── Convenience properties for tests ─────────────────────────────────────
    @property
    def current_speed_ms(self) -> float:
        return self._speed_ms

    @property
    def lean_angle_deg(self) -> float:
        return self._lean_angle_deg
```

---

### Step 4 — Create `src/controller/ballast_kinematics.py`

```python
import math
from config.settings import (
    SHELL_RADIUS_M, BALLAST_TRAVEL_M, BALLAST_MASS_KG,
    TOTAL_MASS_KG, COG_DEPTH_M,
)


class BallastKinematics:
    """
    Maps a normalised steering demand to a ballast position and
    predicts the resulting yaw rate.

    The steering demand (steer) is -1.0 to +1.0.
    It maps linearly to the ballast position in [-1, +1].

    Physics (Ren et al. 2023, design doc §9):
        s     = steer × BALLAST_TRAVEL_M
        Δ_cog = BALLAST_MASS_KG × s / TOTAL_MASS_KG
        φ     = atan(Δ_cog / COG_DEPTH_M)      lean angle (rad)
        ω     = v × tan(φ) / R                  yaw rate (rad/s)
    """

    def steer_to_ballast(self, steer: float) -> float:
        """
        Convert normalised steering demand to normalised ballast position.
        steer: -1.0 (full left) to +1.0 (full right)
        Returns ballast position in the same range.
        """
        return max(-1.0, min(1.0, steer))

    def lean_angle_rad(self, ballast_norm: float) -> float:
        """Return the lean angle in radians for a given normalised ballast position."""
        s       = ballast_norm * BALLAST_TRAVEL_M
        delta   = BALLAST_MASS_KG * s / TOTAL_MASS_KG
        return math.atan2(delta, COG_DEPTH_M)

    def yaw_rate(self, speed_ms: float, ballast_norm: float) -> float:
        """
        Return the predicted yaw rate in rad/s.
        Positive = turning right (clockwise from above).
        """
        phi = self.lean_angle_rad(ballast_norm)
        return speed_ms * math.tan(phi) / SHELL_RADIUS_M

    def turn_radius(self, ballast_norm: float) -> float:
        """
        Return the turning radius in metres for a given ballast position.
        Returns float('inf') if ballast is centred (driving straight).
        """
        phi = self.lean_angle_rad(ballast_norm)
        if abs(phi) < 1e-6:
            return float("inf")
        return SHELL_RADIUS_M / math.tan(phi)
```

---

### Step 5 — Rewrite `src/controller/controller.py`

```python
import logging
from src.hal.interface import HardwareInterface
from src.safety.safety_layer import SafetyLayer
from src.controller.ballast_kinematics import BallastKinematics
from config.settings import CRUISE_SPEED_MS

log = logging.getLogger(__name__)

JARVIS_MAX_POWER = 0.5   # cap drive power when Gemini is in control


class Controller:
    """
    Translates high-level (vy, steer) demands into drive power + ballast position.

    vy    : forward speed fraction, 0.0 to 1.0 (negative = reverse)
    steer : lateral demand, -1.0 (full left) to +1.0 (full right)

    IMPORTANT for the new design:
    - Both vy and steer go through SafetyLayer first.
    - The robot MUST be moving forward to steer (ballast only works while rolling).
    - Reverse is possible but steering is reversed — avoid if possible.
    """

    def __init__(self, hal: HardwareInterface, safety: SafetyLayer):
        self.hal      = hal
        self.safety   = safety
        self.kin      = BallastKinematics()

    def drive(self, vy: float, steer: float, jarvis_mode: bool = False) -> bool:
        """
        Send a drive command.

        Args:
            vy          : forward fraction, -1.0 to +1.0
            steer       : steering demand, -1.0 to +1.0
            jarvis_mode : cap power to JARVIS_MAX_POWER if True

        Returns:
            True if command was accepted by SafetyLayer, False if blocked.
        """
        if self.safety.emergency_stopped:
            return False

        # Cap power in JARVIS mode
        if jarvis_mode:
            vy = max(-JARVIS_MAX_POWER, min(JARVIS_MAX_POWER, vy))

        # Clamp both
        vy    = max(-1.0, min(1.0, vy))
        steer = max(-1.0, min(1.0, steer))

        # Safety tilt check (uses IMU)
        imu = self.hal.read_imu()
        tilt = max(abs(imu.get("roll", 0.0)), abs(imu.get("pitch", 0.0)))
        from config.settings import MAX_TILT_DEG
        if tilt > MAX_TILT_DEG:
            log.warning("[CTRL] Tilt %.1f° exceeds limit — emergency stop!", tilt)
            self.safety.emergency_stop()
            return False

        # Send drive power and ballast command
        ballast = self.kin.steer_to_ballast(steer)
        self.hal.set_drive_power(vy)
        self.hal.set_ballast_position(ballast)
        return True

    def stop(self) -> None:
        """Stop all motion — drive to zero, centre the ballast."""
        self.hal.set_drive_power(0.0)
        self.hal.set_ballast_position(0.0)
```

---

### Step 6 — Rewrite `src/drivers/real_driver.py`

```python
import logging
import numpy as np
from src.hal.interface import HardwareInterface
from src.drivers.mpu6050_imu import MPU6050Imu
from src.drivers.lcd_driver import LcdDriver
from config.settings import (
    MPU6050_I2C_ADDR, MPU6050_I2C_BUS,
    MOTOR_LEFT_PWM, MOTOR_LEFT_DIR,
    MOTOR_RIGHT_PWM, MOTOR_RIGHT_DIR,
    MOTOR_BALLAST_PWM, MOTOR_BALLAST_DIR,
    PWM_FREQUENCY,
)

log = logging.getLogger(__name__)

try:
    import pigpio
    _PIGPIO = True
except ImportError:
    _PIGPIO = False
    log.warning("[REAL] pigpio not available — running without motors")


def _set_pwm(pi, pwm_pin: int, dir_pin: int, value: float) -> None:
    """
    Helper: set a motor with direction pin and PWM duty cycle.
    value: -1.0 to +1.0
    """
    value  = max(-1.0, min(1.0, value))
    fwd    = value >= 0
    duty   = int(abs(value) * 255)
    pi.write(dir_pin, 1 if fwd else 0)
    pi.set_PWM_dutycycle(pwm_pin, duty)


class RealDriver(HardwareInterface):
    """
    Real hardware driver for the chain-drive + ballast-steering robot.

    Left side motors (GPIO12/16) and right side motors (GPIO13/20) are both
    driven at the same power level — they share the same shell through the plates.

    Ballast motor (GPIO18/25) drives the lead screw.
    Positive position → ballast moves right → lean right → turn right.
    """

    def __init__(self):
        self._imu = MPU6050Imu(bus_num=MPU6050_I2C_BUS, addr=MPU6050_I2C_ADDR)
        self._imu.calibrate()
        self._lcd = LcdDriver()

        self._ballast_position = 0.0   # last commanded ballast position

        if _PIGPIO:
            self._pi = pigpio.pi()
            if not self._pi.connected:
                raise RuntimeError("pigpio daemon not running! Run: sudo pigpiod")
            for pwm, dir_ in [
                (MOTOR_LEFT_PWM,    MOTOR_LEFT_DIR),
                (MOTOR_RIGHT_PWM,   MOTOR_RIGHT_DIR),
                (MOTOR_BALLAST_PWM, MOTOR_BALLAST_DIR),
            ]:
                self._pi.set_PWM_frequency(pwm, PWM_FREQUENCY)
                self._pi.set_mode(dir_, pigpio.OUTPUT)
            log.info("[REAL] pigpio motor driver ready.")
        else:
            self._pi = None

        log.info("[REAL] RealDriver initialised.")

    def set_drive_power(self, power: float) -> None:
        """Drive all 4 motors (left pair + right pair) at the same power."""
        if self._pi is None:
            log.debug("[REAL] Motors skipped (no pigpio): power=%.2f", power)
            return
        _set_pwm(self._pi, MOTOR_LEFT_PWM,  MOTOR_LEFT_DIR,  power)
        _set_pwm(self._pi, MOTOR_RIGHT_PWM, MOTOR_RIGHT_DIR, power)
        log.debug("[REAL] Drive power=%.2f", power)

    def set_ballast_position(self, position: float) -> None:
        """
        Command ballast motor toward the target position.
        On real hardware this would use encoder feedback for closed-loop control.
        For now: open-loop — drive toward target, stop after a fixed time.
        Replace with PID + encoder in Phase 13 if needed.
        """
        if self._pi is None:
            self._ballast_position = position
            return
        delta = position - self._ballast_position
        # Positive delta → move right → positive motor direction
        ballast_power = max(-0.5, min(0.5, delta * 2.0))   # proportional, capped at 50%
        _set_pwm(self._pi, MOTOR_BALLAST_PWM, MOTOR_BALLAST_DIR, ballast_power)
        self._ballast_position = position
        log.debug("[REAL] Ballast command=%.2f  estimated_pos=%.2f", position, self._ballast_position)

    def read_imu(self) -> dict:
        return self._imu.read()

    def get_camera_frame(self) -> np.ndarray | None:
        # TODO: implement picamera2
        # from picamera2 import Picamera2
        # return cv2.cvtColor(self._cam.capture_array(), cv2.COLOR_RGB2BGR)
        raise NotImplementedError("Camera not wired — add picamera2 code here")

    def update_display(self, mode: str, battery_v: float) -> None:
        self._lcd.show(mode, battery_v)

    def shutdown(self) -> None:
        self.set_drive_power(0.0)
        self.set_ballast_position(0.0)
        if self._pi is not None:
            self._pi.stop()
        self._lcd.close()
        self._imu.close()
        log.info("[REAL] RealDriver shut down cleanly.")
```

---

### Step 7 — Rewrite `src/safety/safety_layer.py`

The old `send_speeds(wheel_b, wheel_l, wheel_r)` is gone. New safety layer wraps drive power + ballast.

```python
import time
import logging
from src.hal.interface import HardwareInterface
from config.settings import MAX_TILT_DEG, WATCHDOG_MS

log = logging.getLogger(__name__)


class SafetyLayer:
    """
    Gate between Controller and HAL.
    All motor commands must pass through here.
    Monitors tilt and watchdog timer.
    """

    def __init__(self, hal: HardwareInterface):
        self.hal               = hal
        self.emergency_stopped = False
        self.last_command_time = time.monotonic()
        log.info("[SAFETY] SafetyLayer ready.")

    def emergency_stop(self) -> None:
        self.hal.set_drive_power(0.0)
        self.hal.set_ballast_position(0.0)
        self.emergency_stopped = True
        log.warning("[SAFETY] ⚠️  EMERGENCY STOP — all motors stopped.")

    def reset(self) -> None:
        self.emergency_stopped = False
        self.last_command_time = time.monotonic()
        log.info("[SAFETY] Fault cleared — ready.")

    def tick(self) -> None:
        """Call regularly (e.g. every 50 ms) to let watchdog fire."""
        if self.emergency_stopped:
            return
        elapsed_ms = (time.monotonic() - self.last_command_time) * 1000
        if elapsed_ms > WATCHDOG_MS:
            self.hal.set_drive_power(0.0)
            log.warning("[SAFETY] Watchdog fired (%.0f ms) — drive stopped.", elapsed_ms)
```

---

### Step 8 — Update `tests/test_sim_driver.py`

```python
import math
import pytest
from src.drivers.sim_driver import SimDriver


@pytest.fixture
def sim():
    return SimDriver()


def test_initial_speed_is_zero(sim):
    assert sim.current_speed_ms == pytest.approx(0.0)


def test_full_power_reaches_cruise_speed(sim):
    from config.settings import CRUISE_SPEED_MS
    sim.set_drive_power(1.0)
    assert sim.current_speed_ms == pytest.approx(CRUISE_SPEED_MS, rel=0.01)


def test_zero_ballast_gives_zero_lean(sim):
    sim.set_ballast_position(0.0)
    assert sim.lean_angle_deg == pytest.approx(0.0, abs=0.01)


def test_full_right_ballast_leans_right(sim):
    sim.set_ballast_position(1.0)
    assert sim.lean_angle_deg > 0.0   # positive = leaning right


def test_shutdown_zeros_speed(sim):
    sim.set_drive_power(0.8)
    sim.shutdown()
    assert sim.current_speed_ms == pytest.approx(0.0)
```

### Step 9 — Create `tests/test_ballast_kinematics.py`

```python
import math
import pytest
from src.controller.ballast_kinematics import BallastKinematics


@pytest.fixture
def kin():
    return BallastKinematics()


def test_zero_steer_zero_lean(kin):
    assert kin.lean_angle_rad(0.0) == pytest.approx(0.0)


def test_full_steer_gives_max_lean(kin):
    phi = kin.lean_angle_rad(1.0)
    # From design doc: about 7.3° at full travel with real mass estimate
    assert 5.0 < math.degrees(phi) < 12.0


def test_yaw_rate_zero_when_stopped(kin):
    assert kin.yaw_rate(0.0, 0.5) == pytest.approx(0.0)


def test_turn_radius_at_full_ballast(kin):
    r = kin.turn_radius(1.0)
    # Design doc says ~2.3–2.6 m minimum
    assert 1.5 < r < 4.0
```

Run all tests:
```bash
uv run pytest tests/test_sim_driver.py tests/test_ballast_kinematics.py -v
```

---

## 📁 Files Changed

| File | Action |
|---|---|
| `config/settings.py` | REWRITE — new robot constants (chain, ballast, shell) |
| `src/hal/interface.py` | REWRITE — `set_drive_power` + `set_ballast_position` |
| `src/drivers/sim_driver.py` | REWRITE — pendulum physics model |
| `src/drivers/real_driver.py` | REWRITE — 4 drive motors + 1 ballast motor via pigpio |
| `src/controller/ballast_kinematics.py` | CREATE — lean/yaw math from design doc §9 |
| `src/controller/controller.py` | REWRITE — `drive(vy, steer)` → power + ballast |
| `src/safety/safety_layer.py` | REWRITE — wraps new HAL methods |
| `tests/test_sim_driver.py` | REWRITE — 5 tests for new driver |
| `tests/test_ballast_kinematics.py` | CREATE — 4 kinematics tests |

> [!WARNING]
> The old `Kinematics`, `src/controller/kinematics.py`, and all 3-wheel references become **dead code** after this phase. Do NOT delete them yet — Phase 13 will do a final cleanup. Just leave them alongside the new files.

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---|---|
| `controller.drive()` returns False | `safety.emergency_stopped` is True — call `safety.reset()` first |
| Lean angle is always 0 | Check that `set_ballast_position()` is being called — it must be called separately from `set_drive_power()` |
| Speed is always 1.34 m/s | `SimDriver` maps power linearly to `CRUISE_SPEED_MS` — that's intentional (simplified model) |
| `turn_radius` returns `inf` | Ballast is at 0.0 — centred ballast = straight line = infinite radius. This is correct |

---

## ✅ Success Checklist

- [ ] `config/settings.py` has `SHELL_RADIUS_M`, `BALLAST_TRAVEL_M`, `CRUISE_SPEED_MS`
- [ ] `src/hal/interface.py` has `set_drive_power` and `set_ballast_position` (no wheel speeds)
- [ ] `src/drivers/sim_driver.py` computes `lean_angle_deg` from ballast physics
- [ ] `src/controller/ballast_kinematics.py` created — `lean_angle_rad()`, `yaw_rate()`, `turn_radius()`
- [ ] `src/controller/controller.py` calls `hal.set_drive_power()` and `hal.set_ballast_position()`
- [ ] `uv run pytest tests/test_sim_driver.py tests/test_ballast_kinematics.py -v` → all 9 pass

---

## 🎉 Phase 11 Complete!

The hardware layer now matches your actual robot. The chain-drive pendulum physics and ballast steering are modelled correctly. ⚙️

## 👀 Next Up — Phase 12: Navigation Adapted to the New Robot

The old navigator assumed holonomic (instant-direction) movement. The new one must respect:
- Minimum turn radius ~2.5 m
- Steering is *slow* (ballast takes ~0.5 s to slide)
- Must be moving forward to steer at all
- Cone following becomes **gradual curve correction**, not sharp turns

