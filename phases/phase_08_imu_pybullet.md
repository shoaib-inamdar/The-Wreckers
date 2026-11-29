# 🤖 Phase 8 — MPU-6050 Real IMU + PyBullet Physics Simulation

> **Stop after this phase and tell me "Phase 8 done!" when finished!**

---

## 🎯 Goal

Two parallel wins this phase:

**Part A — Real IMU:** Wire the MPU-6050 gyroscope/accelerometer into your code. The `RealDriver` will read actual tilt angles and feed them into `SafetyLayer`. If the robot tips over, it stops for real.

**Part B — PyBullet Sim:** Simulate your 3-omni-wheel sphere in physics. You can tune your kinematics, test cone-avoidance logic, and prep for the Phase 2 Simulation Audit (**November 15 — only 6 days away!**) without touching hardware.

---

## 🏗️ Architecture After Phase 8

```
                    ┌─────────────────────────────┐
                    │      config/settings.py      │
                    │  USE_REAL_HARDWARE = False   │◄── flip to True on Pi
                    └──────────────┬──────────────┘
                                   │
              ┌────────────────────┴──────────────────┐
              │                                        │
        USE_REAL = False                        USE_REAL = True
              │                                        │
       ┌──────▼──────┐                       ┌────────▼────────┐
       │  SimDriver  │                       │   RealDriver    │
       │  (Phase 2)  │                       │  + MPU-6050 IMU │◄── NEW Part A
       └──────┬──────┘                       └────────┬────────┘
              │                                        │
              └───────────────┬────────────────────────┘
                              │
                       SafetyLayer
                       (uses read_imu() from whichever driver)

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Part B — PyBullet loop (runs standalone, no server needed):

    sim/pybullet_sim.py
         │
         ├── Loads sphere URDF  (700mm dia, 3 virtual wheel joints)
         ├── Applies your Kinematics matrix forces each step
         ├── Runs Planner → Controller → forces
         └── Renders in real-time (GUI window on your PC)
```

---

## 🛠️ New Files This Phase

```
The-Wreckers/
├── src/
│   └── drivers/
│       └── mpu6050_imu.py        ← Part A: MPU-6050 reader class
│   └── drivers/
│       └── real_driver.py        ← EDIT: wire in MPU6050Imu
├── sim/
│   ├── __init__.py               ← empty
│   ├── sphere.urdf               ← Part B: PyBullet robot definition
│   └── pybullet_sim.py           ← Part B: physics sim loop
├── config/
│   └── settings.py               ← EDIT: add USE_REAL_HARDWARE flag
└── tests/
    └── test_imu.py               ← 4 tests (no real hardware needed)
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Install Dependencies

```bash
uv add smbus2 pybullet
```

- `smbus2` — I²C communication with MPU-6050 (Linux/Pi only; on Windows it imports but raises on actual read — that's fine, tests mock it)
- `pybullet` — physics simulation

Verify:
```bash
uv run python -c "import pybullet; print('PyBullet', pybullet.__version__)"
uv run python -c "import smbus2; print('smbus2 ready')"
```

---

### Step 2 — Add `USE_REAL_HARDWARE` to `config/settings.py`

Add these two lines at the bottom of `config/settings.py`:

```python
# ── Hardware selection ─────────────────────────────────────────────────────────
USE_REAL_HARDWARE  = False   # set True on Raspberry Pi with real motors + MPU-6050
MPU6050_I2C_ADDR   = 0x68   # default I2C address (AD0 pin low); use 0x69 if AD0 high
MPU6050_I2C_BUS    = 1      # I2C bus number on Raspberry Pi (almost always 1)
```

---

### Step 3 — Create `src/drivers/mpu6050_imu.py`

This class talks directly to the MPU-6050 over I²C using the register map from the datasheet.

```python
import math
import time
import logging

try:
    import smbus2
    _SMBUS_AVAILABLE = True
except ImportError:
    _SMBUS_AVAILABLE = False

log = logging.getLogger(__name__)

# ── MPU-6050 register addresses (from datasheet) ───────────────────────────────
_REG_PWR_MGMT_1   = 0x6B
_REG_ACCEL_XOUT_H = 0x3B   # 6 bytes: AX_H, AX_L, AY_H, AY_L, AZ_H, AZ_L
_REG_GYRO_XOUT_H  = 0x43   # 6 bytes: GX_H, GX_L, GY_H, GY_L, GZ_H, GZ_L

# ── Scale factors ──────────────────────────────────────────────────────────────
# Default ranges after power-on:
#   Accelerometer: ±2g  → LSB = 16384 counts/g
#   Gyroscope:     ±250°/s → LSB = 131 counts/(°/s)
_ACCEL_SCALE = 16384.0
_GYRO_SCALE  = 131.0
_G           = 9.80665     # m/s²


class MPU6050Imu:
    """
    Driver for the MPU-6050 6-axis IMU over I²C.

    Provides roll, pitch, yaw (from gyro integration), and raw accelerations.
    Call calibrate() once on flat ground before use.
    """

    def __init__(self, bus_num: int = 1, addr: int = 0x68):
        if not _SMBUS_AVAILABLE:
            raise RuntimeError(
                "smbus2 not installed or not on Linux. "
                "Run: uv add smbus2"
            )
        self._bus  = smbus2.SMBus(bus_num)
        self._addr = addr

        # Wake the MPU-6050 (it boots in sleep mode)
        self._bus.write_byte_data(self._addr, _REG_PWR_MGMT_1, 0x00)
        time.sleep(0.1)

        # Calibration offsets (set by calibrate())
        self._ax_off = 0.0
        self._ay_off = 0.0
        self._az_off = 0.0
        self._gx_off = 0.0
        self._gy_off = 0.0

        # Gyro-integrated yaw (degrees)
        self._yaw        = 0.0
        self._last_time  = time.monotonic()

        log.info("[IMU] MPU-6050 ready on bus %d addr 0x%02X", bus_num, addr)

    def _read_raw_data(self, reg: int) -> int:
        """Read a signed 16-bit value from two consecutive registers."""
        high = self._bus.read_byte_data(self._addr, reg)
        low  = self._bus.read_byte_data(self._addr, reg + 1)
        value = (high << 8) | low
        # Convert to signed
        if value > 32767:
            value -= 65536
        return value

    def _read_accel(self) -> tuple[float, float, float]:
        """Return (ax, ay, az) in m/s²."""
        ax = self._read_raw_data(_REG_ACCEL_XOUT_H)     / _ACCEL_SCALE * _G
        ay = self._read_raw_data(_REG_ACCEL_XOUT_H + 2) / _ACCEL_SCALE * _G
        az = self._read_raw_data(_REG_ACCEL_XOUT_H + 4) / _ACCEL_SCALE * _G
        return ax - self._ax_off, ay - self._ay_off, az - self._az_off

    def _read_gyro(self) -> tuple[float, float, float]:
        """Return (gx, gy, gz) in degrees/s."""
        gx = self._read_raw_data(_REG_GYRO_XOUT_H)     / _GYRO_SCALE
        gy = self._read_raw_data(_REG_GYRO_XOUT_H + 2) / _GYRO_SCALE
        gz = self._read_raw_data(_REG_GYRO_XOUT_H + 4) / _GYRO_SCALE
        return gx - self._gx_off, gy - self._gy_off, gz

    def calibrate(self, samples: int = 200) -> None:
        """
        Average N readings on flat ground to find the zero offset.
        Keep the robot perfectly still during this call (~2 seconds).
        """
        log.info("[IMU] Calibrating — keep robot still...")
        ax_sum = ay_sum = az_sum = gx_sum = gy_sum = 0.0

        for _ in range(samples):
            ax, ay, az = self._read_accel()
            gx, gy, _  = self._read_gyro()
            ax_sum += ax;  ay_sum += ay;  az_sum += az
            gx_sum += gx;  gy_sum += gy
            time.sleep(0.01)

        self._ax_off = ax_sum / samples          # should be ~0 on flat ground
        self._ay_off = ay_sum / samples          # should be ~0 on flat ground
        self._az_off = az_sum / samples - _G     # remove gravity (should be ~9.8)
        self._gx_off = gx_sum / samples
        self._gy_off = gy_sum / samples
        log.info("[IMU] Calibration done. Offsets: ax=%.3f ay=%.3f az=%.3f gx=%.3f gy=%.3f",
                 self._ax_off, self._ay_off, self._az_off, self._gx_off, self._gy_off)

    def read(self) -> dict:
        """
        Return the current IMU reading.

        Keys match HardwareInterface.read_imu() exactly:
            roll   — tilt left/right  (degrees, +ve = right side down)
            pitch  — tilt front/back  (degrees, +ve = nose down)
            yaw    — heading          (degrees, integrated from gyro — drifts over time)
            ax, ay, az — acceleration (m/s²)
        """
        ax, ay, az = self._read_accel()
        gx, gy, gz = self._read_gyro()

        now     = time.monotonic()
        dt      = now - self._last_time
        self._last_time = now

        # Roll and pitch from accelerometer (complementary filter would be better but
        # pure accel is good enough for the tilt-safety check in Phase 8)
        roll  = math.degrees(math.atan2(ay, az))
        pitch = math.degrees(math.atan2(-ax, math.sqrt(ay**2 + az**2)))

        # Yaw from gyro integration (accumulates drift — good for short bursts)
        self._yaw += gz * dt

        return {
            "roll":  roll,
            "pitch": pitch,
            "yaw":   self._yaw,
            "ax":    ax,
            "ay":    ay,
            "az":    az + _G,   # az_off already removed gravity; add it back for interface compatibility
        }

    def close(self) -> None:
        self._bus.close()
```

---

### Step 4 — Update `src/drivers/real_driver.py`

Replace the whole file with:

```python
import logging
from src.hal.interface import HardwareInterface
from src.drivers.mpu6050_imu import MPU6050Imu
from config.settings import MPU6050_I2C_ADDR, MPU6050_I2C_BUS

log = logging.getLogger(__name__)


class RealDriver(HardwareInterface):
    """
    Driver for the physical Raspberry Pi robot.
    - IMU: MPU-6050 over I2C (implemented this phase)
    - Motors: pigpio PWM (Phase 10)
    - Camera: picamera2 (Phase 10)
    - Display: luma.oled SSD1306 (Phase 10)
    """

    def __init__(self):
        self._imu = MPU6050Imu(bus_num=MPU6050_I2C_BUS, addr=MPU6050_I2C_ADDR)
        self._imu.calibrate()
        log.info("[REAL] RealDriver ready. IMU calibrated.")

    def set_motor_speeds(self, wheel_b: float, wheel_l: float, wheel_r: float) -> None:
        # Phase 10: implement pigpio PWM here
        raise NotImplementedError("Motor driver not wired yet — Phase 10")

    def read_imu(self) -> dict:
        return self._imu.read()

    def get_camera_frame(self):
        # Phase 10: implement picamera2 here
        raise NotImplementedError("Camera not wired yet — Phase 10")

    def shutdown(self) -> None:
        self._imu.close()
        log.info("[REAL] RealDriver shut down.")

    def update_display(self, mode: str, battery_v: float) -> None:
        # Phase 10: implement luma.oled here
        raise NotImplementedError("Display not wired yet — Phase 10")
```

---

### Step 5 — Create `tests/test_imu.py`

```python
import math
import pytest
from unittest.mock import MagicMock, patch, call


# ── Helper: build a fake MPU6050Imu without real I2C ─────────────────────────
@pytest.fixture
def fake_imu():
    """
    Patch smbus2.SMBus so MPU6050Imu.__init__ doesn't need real hardware.
    Returns a (imu, mock_bus) pair.
    """
    with patch("src.drivers.mpu6050_imu._SMBUS_AVAILABLE", True), \
         patch("src.drivers.mpu6050_imu.smbus2") as mock_smbus2:

        mock_bus = MagicMock()
        mock_smbus2.SMBus.return_value = mock_bus

        from src.drivers.mpu6050_imu import MPU6050Imu
        imu = MPU6050Imu(bus_num=1, addr=0x68)
        yield imu, mock_bus


# ── 1. Init wakes the chip ────────────────────────────────────────────────────
def test_init_wakes_chip(fake_imu):
    imu, bus = fake_imu
    # write_byte_data(addr, REG_PWR_MGMT_1=0x6B, 0x00) must have been called
    bus.write_byte_data.assert_called_once_with(0x68, 0x6B, 0x00)


# ── 2. read() returns all required keys ───────────────────────────────────────
def test_read_returns_required_keys(fake_imu):
    imu, bus = fake_imu
    # Make read_byte_data return 0 (flat, stationary)
    bus.read_byte_data.return_value = 0

    result = imu.read()
    for key in ("roll", "pitch", "yaw", "ax", "ay", "az"):
        assert key in result, f"Missing key: {key}"


# ── 3. Flat orientation gives near-zero roll and pitch ────────────────────────
def test_flat_gives_zero_tilt(fake_imu):
    imu, bus = fake_imu
    # Simulate: ax=0, ay=0, az=+1g (LSB = 16384 for ±2g range, 1g = 16384)
    # _read_raw_data reads HIGH byte then LOW byte from consecutive registers
    # For az = +1g: raw = +16384 → high=0x40, low=0x00
    # We'll return all zeros except az channel (registers 3B+4, 3B+5)
    # Easiest: mock _read_raw_data directly
    imu._read_raw_data = lambda reg: 16384 if reg == 0x3F else 0  # 0x3F = AZ_H

    result = imu.read()
    assert abs(result["roll"])  < 1.0, f"Roll should be ~0, got {result['roll']}"
    assert abs(result["pitch"]) < 1.0, f"Pitch should be ~0, got {result['pitch']}"


# ── 4. 90° tilt gives ~90° roll ───────────────────────────────────────────────
def test_sideways_tilt_gives_90_roll(fake_imu):
    imu, bus = fake_imu
    # Simulate: ay=+1g (tipped right), az=0
    # atan2(ay, az) = atan2(+1, 0) = 90°
    imu._read_raw_data = lambda reg: 16384 if reg == 0x3D else 0  # 0x3D = AY_H

    result = imu.read()
    assert abs(result["roll"] - 90.0) < 2.0, f"Expected ~90°, got {result['roll']}"
```

Run tests:
```bash
uv run pytest tests/test_imu.py -v
```

---

### Step 6 — Create `sim/sphere.urdf`

URDF is an XML file that describes the robot's physical shape to PyBullet.

```xml
<?xml version="1.0"?>
<robot name="wrecking_ball">

  <!-- Main sphere body -->
  <link name="base_link">
    <visual>
      <geometry>
        <sphere radius="0.350"/>
      </geometry>
      <material name="grey">
        <color rgba="0.7 0.7 0.7 0.5"/>
      </material>
    </visual>
    <collision>
      <geometry>
        <sphere radius="0.350"/>
      </geometry>
    </collision>
    <inertial>
      <!-- Mass 3 kg, sphere moment of inertia: I = 2/5 * m * r^2 -->
      <mass value="3.0"/>
      <inertia ixx="0.294" ixy="0" ixz="0"
               iyy="0.294" iyz="0"
               izz="0.294"/>
    </inertial>
  </link>

  <!-- Inner frame (visualised as a small box at the centre) -->
  <link name="inner_frame">
    <visual>
      <geometry>
        <box size="0.1 0.1 0.05"/>
      </geometry>
      <material name="orange">
        <color rgba="1.0 0.5 0.0 1.0"/>
      </material>
    </visual>
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.001" ixy="0" ixz="0"
               iyy="0.001" iyz="0"
               izz="0.001"/>
    </inertial>
  </link>

  <!-- Fixed joint: inner frame sits at the sphere centre -->
  <joint name="frame_joint" type="fixed">
    <parent link="base_link"/>
    <child  link="inner_frame"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>

</robot>
```

---

### Step 7 — Create `sim/pybullet_sim.py`

```python
"""
PyBullet physics simulation for Wrecking Ball.

Runs the full Planner → Controller → Kinematics pipeline
and applies the resulting forces to a sphere in the physics engine.

Usage:
    uv run python sim/pybullet_sim.py

The GUI window opens. The sphere will drive forward automatically
(cone perception is stubbed — always "gap in front").

Controls during sim:
    Q / ESC  — quit
"""

import time
import math
from pathlib import Path

import pybullet as p
import pybullet_data

from config.settings import (
    WHEEL_ANGLES_RAD,
    WHEEL_RADIUS_M,
    FRAME_RADIUS_M,
    MAX_SPEED_MS,
)
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.controller.kinematics import Kinematics
from src.controller.controller import Controller
from src.planner.planner import Planner
from src.perception.result import PerceptionResult, ConeDetection


# ── Sim constants ──────────────────────────────────────────────────────────────
SPHERE_RADIUS  = 0.350      # metres — must match sphere.urdf
SIM_STEP       = 1 / 240    # seconds (PyBullet default timestep)
FORCE_SCALE    = 50.0       # Newtons per unit of normalised wheel speed
                             # tune this until the sphere moves at a realistic speed


def build_fake_perception(steer_error: float = 0.0, gap_width: float = 200.0) -> PerceptionResult:
    """
    Return a PerceptionResult as if the camera saw a perfect gap ahead.
    steer_error: pixels left/right from centre (+ve = gap is to the right)
    gap_width:   pixels (200 = comfortable)
    """
    left_cone  = ConeDetection(side="left",  x=320 - gap_width // 2, y=240, radius=20, color="yellow")
    right_cone = ConeDetection(side="right", x=320 + gap_width // 2, y=240, radius=20, color="red")
    return PerceptionResult(cones=[left_cone, right_cone], image_width=640)


def run_sim(duration_seconds: float = 30.0) -> None:
    """
    Main simulation loop.

    Args:
        duration_seconds: how long to run before auto-closing (0 = run forever)
    """
    # ── Connect to PyBullet ───────────────────────────────────────────────────
    client = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(SIM_STEP)

    # Nice camera angle in the GUI window
    p.resetDebugVisualizerCamera(
        cameraDistance=2.5,
        cameraYaw=45,
        cameraPitch=-30,
        cameraTargetPosition=[0, 0, 0],
    )

    # ── Load ground plane + sphere ────────────────────────────────────────────
    p.loadURDF("plane.urdf")

    urdf_path = str(Path(__file__).parent / "sphere.urdf")
    sphere_id = p.loadURDF(
        urdf_path,
        basePosition=[0, 0, SPHERE_RADIUS + 0.01],   # start just above ground
        baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
    )

    # ── Build the software stack ──────────────────────────────────────────────
    hal        = SimDriver()
    safety     = SafetyLayer(hal)
    mode_fsm   = ModeStateMachine(safety)
    controller = Controller(hal, safety)
    planner    = Planner()
    kinematics = Kinematics()

    # Switch to NORMAL mode so safety layer allows commands
    mode_fsm.request_mode(__import__("src.modes.mode_enum", fromlist=["Mode"]).Mode.NORMAL)

    # ── Precompute wheel directions for force application ─────────────────────
    # Each wheel pushes the sphere in the direction perpendicular to its spoke.
    # Wheel B at θ=90°  → pushes in direction θ+90° = 180° = (-1, 0)
    # Wheel L at θ=210° → pushes in direction 300°
    # Wheel R at θ=330° → pushes in direction 60°
    wheel_keys  = ["B", "L", "R"]
    wheel_dirs  = []
    for key in wheel_keys:
        theta = WHEEL_ANGLES_RAD[key]
        # Force direction = perpendicular to the spoke (tangential)
        fx = -math.sin(theta)
        fy =  math.cos(theta)
        wheel_dirs.append((fx, fy))

    # ── Simulation loop ───────────────────────────────────────────────────────
    start_time = time.time()
    step       = 0

    print("[SIM] Running. Close the PyBullet window or press Q in terminal to stop.")

    try:
        while True:
            # Exit conditions
            if duration_seconds > 0 and (time.time() - start_time) > duration_seconds:
                break
            if not p.isConnected(client):
                break

            # Every 10 physics steps (~24 Hz) run the AI pipeline
            if step % 10 == 0:
                perception = build_fake_perception(steer_error=0.0)
                vy, steer  = planner.plan(perception)

                # Get wheel speeds from kinematics
                omega_z  = -steer * 1.0
                w_B, w_L, w_R = kinematics.compute(0.0, vy * MAX_SPEED_MS, omega_z)
                n_B, n_L, n_R = kinematics.normalise(w_B, w_L, w_R)
                speeds = [n_B, n_L, n_R]

                # Apply forces to the sphere (simulates wheel traction)
                pos, _ = p.getBasePositionAndOrientation(sphere_id)
                for i, (fx, fy) in enumerate(wheel_dirs):
                    force_mag = speeds[i] * FORCE_SCALE
                    p.applyExternalForce(
                        sphere_id, -1,
                        forceObj=[fx * force_mag, fy * force_mag, 0],
                        posObj=pos,
                        flags=p.WORLD_FRAME,
                    )

            p.stepSimulation()
            step += 1

            # Print position every 240 steps (~1 second)
            if step % 240 == 0:
                pos, orn = p.getBasePositionAndOrientation(sphere_id)
                roll, pitch, yaw = p.getEulerFromQuaternion(orn)
                print(f"[SIM] t={step*SIM_STEP:.1f}s  pos=({pos[0]:.2f},{pos[1]:.2f})  "
                      f"roll={math.degrees(roll):.1f}°  pitch={math.degrees(pitch):.1f}°")

            time.sleep(SIM_STEP)   # real-time pacing

    finally:
        p.disconnect()
        print("[SIM] Disconnected.")


if __name__ == "__main__":
    run_sim(duration_seconds=0)   # 0 = run until window closed
```

Also create `sim/__init__.py` (empty file).

Run the simulation:
```bash
uv run python sim/pybullet_sim.py
```
A GUI window opens. You should see the grey sphere slowly rolling forward across the ground plane. ✅

---

### Step 8 — Wire It All Together in `server.py`

Add `USE_REAL_HARDWARE` driver selection. Find this block in `server.py`:

```python
# ── Hardware stack (SimDriver until Phase 10) ──────────────────────────────────
_hal        = SimDriver()
```

Replace it with:

```python
# ── Hardware stack ─────────────────────────────────────────────────────────────
from config.settings import USE_REAL_HARDWARE
if USE_REAL_HARDWARE:
    from src.drivers.real_driver import RealDriver
    _hal = RealDriver()
else:
    _hal = SimDriver()
```

---

## 📁 Files Changed

| File | Action |
|------|--------|
| `config/settings.py` | EDIT — add `USE_REAL_HARDWARE`, `MPU6050_I2C_ADDR`, `MPU6050_I2C_BUS` |
| `src/drivers/mpu6050_imu.py` | CREATE — full MPU-6050 I²C driver |
| `src/drivers/real_driver.py` | EDIT — wire in `MPU6050Imu`, stub motor/camera/display for Phase 10 |
| `sim/__init__.py` | CREATE — empty |
| `sim/sphere.urdf` | CREATE — sphere robot URDF |
| `sim/pybullet_sim.py` | CREATE — full PyBullet simulation loop |
| `src/api/server.py` | EDIT — add `USE_REAL_HARDWARE` driver selection |
| `tests/test_imu.py` | CREATE — 4 IMU tests (no hardware needed) |

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| `OSError: [Errno 2] No such file or directory: '/dev/i2c-1'` | You're running on Windows/PC — this is expected. The IMU only works on the Pi. Tests mock it correctly. |
| PyBullet window opens but sphere doesn't move | Increase `FORCE_SCALE` in `pybullet_sim.py` (try 100 or 200) |
| PyBullet window opens then immediately closes | You have an exception — run with `uv run python sim/pybullet_sim.py 2>&1` to see the error |
| `ModuleNotFoundError: No module named 'smbus2'` | Run `uv add smbus2` |
| `calibrate()` hangs | It waits 200 × 10 ms = 2 seconds — normal, just wait |
| `atan2` gives unexpected angles | Roll/pitch from accelerometer are only accurate when stationary. Add a complementary filter in Phase 10 |
| `USE_REAL_HARDWARE = True` crashes on PC | Expected — `RealDriver.__init__` tries to open the I²C bus. Only set True on the Pi. |

---

## ✅ Success Checklist

- [ ] `uv add smbus2 pybullet` succeeds
- [ ] `config/settings.py` has `USE_REAL_HARDWARE = False`, `MPU6050_I2C_ADDR = 0x68`
- [ ] `src/drivers/mpu6050_imu.py` created — `MPU6050Imu` class with `read()` and `calibrate()`
- [ ] `src/drivers/real_driver.py` updated — uses `MPU6050Imu` in `read_imu()`
- [ ] `sim/__init__.py` created (empty)
- [ ] `sim/sphere.urdf` created — sphere with 0.350 m radius, mass 3 kg
- [ ] `sim/pybullet_sim.py` created — sphere rolls forward in the GUI
- [ ] `uv run pytest tests/test_imu.py -v` → 4 tests pass
- [ ] `uv run python sim/pybullet_sim.py` → GUI window opens, sphere moves forward
- [ ] Server still starts: `uv run python -m src.api.server` → no errors

---

## 🎉 Phase 8 Complete!

You have **real sensor code** and a **physics simulation** running! 🎊

The simulation is your secret weapon for the **November 15 Simulation Audit** — you can demonstrate the sphere navigating a virtual track in the PyBullet window.

---

## 👀 Next Up — Phase 9: Full Autonomous Course Navigation

In Phase 9 we build the full competition pipeline:
- **Gate Runway** (0–15 m): full speed straight
- **Step Ramps** (15–35 m): slow down, detect ramp via pitch sensor, controlled climb
- **Wrecking Zone** (35–55 m): cone avoidance with RED/YELLOW detection
- **Pendulum Gauntlet** (55–75 m): time the swing, burst through at the right moment
- **Score optimizer**: minimise time + zero cone penalties

This is the phase that wins the ₹2,50,000 prize. 🏆

