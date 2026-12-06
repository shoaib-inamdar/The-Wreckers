# 🏐 Wrecking Ball — Complete Build & Test Walkthrough

> **This is your master guide.** It covers hardware wiring, Arduino code, Python drivers,
> the gyro game, cone detection testing, FlySky FS-i6X integration, Raspberry Pi deployment,
> and competition day procedures.
>
> Team: **The Wreckers** · Competition: **Techfest 2026-27 · IIT Bombay · Dec 16–17, 2026**

---

## Table of Contents

1. [MPU-6050 Gyro Sensor — Complete Setup](#part-1-mpu-6050-gyro-sensor)
2. [Gyro Game — Tilt-to-Control](#part-2-gyro-game)
3. [Cone Detection Testing](#part-3-cone-detection-testing)
4. [FlySky FS-i6X RC Controller Integration](#part-4-flysky-fs-i6x-integration)
5. [Raspberry Pi Deployment Guide](#part-5-raspberry-pi-deployment)
6. [Project File Map](#part-6-project-file-map)
7. [Testing Checklist](#part-7-testing-checklist)

---

## Part 1: MPU-6050 Gyro Sensor

### 1.1 Hardware Wiring

We use the MPU-6050 in **two ways**:

| Use Case | Connection | Purpose |
|----------|-----------|---------|
| PC development | MPU-6050 → Arduino Nano → USB → PC | `sim/imu_visualizer.py` and gyro game |
| Competition | MPU-6050 → Raspberry Pi I2C | `src/drivers/mpu6050_imu.py` (real robot) |

#### Arduino Nano Wiring

| MPU-6050 Pin | Arduino Nano Pin | Notes |
|---|---|---|
| VCC | 3.3V | Use 3.3V — NOT 5V! |
| GND | GND | Common ground |
| SDA | A4 | I2C data |
| SCL | A5 | I2C clock |
| INT | D2 | Optional interrupt pin |
| AD0 | GND | Sets I2C address to 0x68 |

#### Raspberry Pi Wiring (for competition)

| MPU-6050 Pin | Pi Physical Pin | BCM | Notes |
|---|---|---|---|
| VCC | Pin 1 | — | 3.3V |
| GND | Pin 6 | — | Ground |
| SDA | Pin 3 | GPIO 2 | I2C SDA |
| SCL | Pin 5 | GPIO 3 | I2C SCL |
| AD0 | Pin 6 | — | GND → address 0x68 |

> [!IMPORTANT]
> Enable I2C on the Pi: `sudo raspi-config → Interface Options → I2C → Yes`
> Then verify: `i2cdetect -y 1` — you should see `68` appear in the grid.

---

### 1.2 Arduino Nano Sketch (complete)

Create a new sketch in Arduino IDE and upload this to your Arduino Nano:

```cpp
// ============================================================
// Wrecking Ball — MPU-6050 Serial Output for PC
// Outputs: ROLL:12.34,PITCH:-5.67,YAW:0.00\n at 115200 baud
// Loop rate: 50 Hz (20ms)
// ============================================================

#include <Wire.h>

// MPU-6050 I2C address (AD0 = GND → 0x68)
#define MPU_ADDR 0x68

// Register addresses
#define REG_PWR_MGMT_1   0x6B
#define REG_ACCEL_XOUT_H 0x3B
#define REG_GYRO_XOUT_H  0x43

// Scale factors
#define ACCEL_SCALE  16384.0f   // ±2g range: 16384 LSB/g
#define GYRO_SCALE   131.0f     // ±250°/s range: 131 LSB/(°/s)

// Complementary filter coefficient
#define ALPHA 0.98f

// State
float roll  = 0.0f;
float pitch = 0.0f;
float yaw   = 0.0f;
unsigned long last_time_ms = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Wake up MPU-6050 (clear sleep bit in PWR_MGMT_1)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);  // 0 = wake up, use internal 8MHz oscillator
  Wire.endTransmission(true);

  delay(100);  // let sensor stabilise
  last_time_ms = millis();
  Serial.println("INIT:OK");
}

void readMPU(float &ax, float &ay, float &az,
             float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);  // 6 accel + 2 temp + 6 gyro bytes

  int16_t ax_raw = (Wire.read() << 8) | Wire.read();
  int16_t ay_raw = (Wire.read() << 8) | Wire.read();
  int16_t az_raw = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();  // skip temperature
  int16_t gx_raw = (Wire.read() << 8) | Wire.read();
  int16_t gy_raw = (Wire.read() << 8) | Wire.read();
  int16_t gz_raw = (Wire.read() << 8) | Wire.read();

  ax = ax_raw / ACCEL_SCALE;
  ay = ay_raw / ACCEL_SCALE;
  az = az_raw / ACCEL_SCALE;
  gx = gx_raw / GYRO_SCALE;  // degrees/sec
  gy = gy_raw / GYRO_SCALE;
  gz = gz_raw / GYRO_SCALE;
}

void loop() {
  unsigned long now_ms = millis();
  float dt = (now_ms - last_time_ms) / 1000.0f;
  last_time_ms = now_ms;

  if (dt <= 0.0f) dt = 0.001f;

  float ax, ay, az, gx, gy, gz;
  readMPU(ax, ay, az, gx, gy, gz);

  // Accelerometer angles (degrees)
  float accel_roll  = atan2(ay, az) * 180.0f / M_PI;
  float accel_pitch = atan2(-ax, az) * 180.0f / M_PI;

  // Complementary filter
  roll  = ALPHA * (roll  + gx * dt) + (1.0f - ALPHA) * accel_roll;
  pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accel_pitch;
  yaw  += gz * dt;  // gyro only (no magnetometer)

  // Output at 50 Hz
  Serial.print("ROLL:");
  Serial.print(roll, 2);
  Serial.print(",PITCH:");
  Serial.print(pitch, 2);
  Serial.print(",YAW:");
  Serial.println(yaw, 2);

  // Maintain 50 Hz
  long elapsed = millis() - now_ms;
  if (elapsed < 20) delay(20 - elapsed);
}
```

**Upload steps:**
1. Open Arduino IDE
2. Tools → Board → Arduino Nano
3. Tools → Processor → ATmega328P (Old Bootloader) if needed
4. Tools → Port → COMx (find which COM port your Nano uses in Device Manager)
5. Upload ✓
6. Open Serial Monitor at 115200 baud — you should see `ROLL:0.00,PITCH:0.00,YAW:0.00` lines

---

### 1.3 Python Serial Reader

Create `sim/imu_serial_reader.py`:

```python
# sim/imu_serial_reader.py
"""
Reads MPU-6050 data from Arduino Nano over USB serial.
Parses: ROLL:12.34,PITCH:-5.67,YAW:0.00

Usage:
    from sim.imu_serial_reader import IMUSerialReader
    reader = IMUSerialReader(port="COM3")   # Windows
    reader = IMUSerialReader(port="/dev/ttyUSB0")  # Linux/Pi
    reader.start()
    data = reader.latest  # {"roll": float, "pitch": float, "yaw": float}
    reader.stop()
"""

import threading
import time
import serial


class IMUSerialReader:
    """Threaded reader for Arduino MPU-6050 serial output."""

    def __init__(self, port: str = "COM3", baud: int = 115200):
        self._port = port
        self._baud = baud
        self._thread: threading.Thread | None = None
        self._running = False
        self._ser: serial.Serial | None = None
        self.latest: dict = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}

    def start(self) -> None:
        self._ser = serial.Serial(self._port, self._baud, timeout=1.0)
        time.sleep(2.0)  # wait for Arduino to reset after DTR toggle
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        print(f"[IMU] Connected to {self._port} at {self._baud} baud")

    def _run(self) -> None:
        while self._running:
            try:
                line = self._ser.readline().decode("utf-8", errors="ignore").strip()
                if line.startswith("ROLL:"):
                    self.latest = self._parse(line)
            except Exception as e:
                print(f"[IMU] Serial error: {e}")
                time.sleep(0.1)

    def _parse(self, line: str) -> dict:
        """Parse 'ROLL:12.34,PITCH:-5.67,YAW:0.00' → dict."""
        result = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        try:
            for part in line.split(","):
                key, val = part.split(":")
                result[key.lower()] = float(val)
        except (ValueError, IndexError):
            pass
        return result

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._ser:
            self._ser.close()
        print("[IMU] Disconnected")


# ── Standalone test ──────────────────────────────────────────────────────────
if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="IMU Serial Reader")
    parser.add_argument("--port", default="COM3", help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    args = parser.parse_args()

    reader = IMUSerialReader(port=args.port)
    reader.start()

    print("Reading IMU — press Ctrl+C to stop")
    try:
        while True:
            d = reader.latest
            print(f"\r  Roll: {d['roll']:+7.2f}°   Pitch: {d['pitch']:+7.2f}°   Yaw: {d['yaw']:+8.2f}°", end="")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
```

Install dependency: `uv add pyserial`

---

### 1.4 Real-time 3D Tilt Visualizer

Create `sim/imu_visualizer.py`:

```python
# sim/imu_visualizer.py
"""
Real-time 3D tilt visualizer for MPU-6050 via Arduino Nano.

Shows a 3D box that tilts in sync with the physical sensor.

Run:
    uv run python sim/imu_visualizer.py --port COM3
    uv run python sim/imu_visualizer.py --port /dev/ttyUSB0

Install first:
    uv add pyserial matplotlib
"""

import argparse
import sys
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# Add project root so we can import from sim/
sys.path.insert(0, ".")
from sim.imu_serial_reader import IMUSerialReader


def make_box_vertices() -> np.ndarray:
    """8 vertices of a unit box centred at origin (representing the robot body)."""
    dx, dy, dz = 1.5, 0.5, 2.0   # width, height, length
    corners = np.array([
        [-dx, -dy, -dz], [+dx, -dy, -dz],
        [+dx, +dy, -dz], [-dx, +dy, -dz],
        [-dx, -dy, +dz], [+dx, -dy, +dz],
        [+dx, +dy, +dz], [-dx, +dy, +dz],
    ])
    return corners


def rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """ZYX Euler rotation matrix."""
    r = np.radians(roll_deg)
    p = np.radians(pitch_deg)
    y = np.radians(yaw_deg)

    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def box_faces(v: np.ndarray) -> list:
    """Return 6 faces of the box as polygon vertex lists."""
    return [
        [v[0], v[1], v[2], v[3]],  # bottom
        [v[4], v[5], v[6], v[7]],  # top
        [v[0], v[1], v[5], v[4]],  # front
        [v[2], v[3], v[7], v[6]],  # back
        [v[0], v[3], v[7], v[4]],  # left
        [v[1], v[2], v[6], v[5]],  # right
    ]


def main(port: str) -> None:
    reader = IMUSerialReader(port=port)
    reader.start()

    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlim([-3, 3]); ax.set_ylim([-3, 3]); ax.set_zlim([-3, 3])
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    ax.set_title("MPU-6050 Real-time Tilt Visualizer\nTilt the sensor to see it move!")

    base_verts = make_box_vertices()
    face_colors = ["#4a90d9", "#7ec8e3", "#2c5f8a", "#1a3a5c", "#5ba3c9", "#9ed8f0"]
    poly = Poly3DCollection(box_faces(base_verts), alpha=0.8)
    poly.set_facecolor(face_colors)
    poly.set_edgecolor("black")
    ax.add_collection3d(poly)

    hud = ax.text2D(0.02, 0.95, "", transform=ax.transAxes,
                    fontsize=11, color="white",
                    bbox=dict(boxstyle="round", facecolor="#1a1a2e", alpha=0.8))

    def update(_frame):
        d = reader.latest
        R = rotation_matrix(d["roll"], d["pitch"], d["yaw"])
        rotated = (R @ base_verts.T).T
        poly.set_verts(box_faces(rotated))
        hud.set_text(
            f"Roll:  {d['roll']:+7.2f}°\n"
            f"Pitch: {d['pitch']:+7.2f}°\n"
            f"Yaw:   {d['yaw']:+8.2f}°"
        )
        return poly, hud

    ani = animation.FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    plt.tight_layout()

    try:
        plt.show()
    finally:
        reader.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="IMU 3D Tilt Visualizer")
    parser.add_argument("--port", default="COM3", help="Arduino serial port")
    args = parser.parse_args()
    main(args.port)
```

**Run:** `uv run python sim/imu_visualizer.py --port COM3`

---

### 1.5 Raspberry Pi Direct I2C Driver

The full MPU-6050 driver for the Pi is at `src/drivers/mpu6050_imu.py`. Here is the complete, correct version:

```python
# src/drivers/mpu6050_imu.py
"""
MPU-6050 IMU driver for Raspberry Pi (direct I2C).

Thread-safe. Runs a background thread at 50 Hz.
Returns: {"roll", "pitch", "yaw", "ax", "ay", "az"}

Install: uv add smbus2
Verify wiring: i2cdetect -y 1   (should show '68')
"""

import math
import threading
import time
import logging

try:
    import smbus2
    _SMBUS_AVAILABLE = True
except ImportError:
    _SMBUS_AVAILABLE = False
    print("[MPU6050] smbus2 not installed — using zero fallback. Run: uv add smbus2")

log = logging.getLogger(__name__)

# Register addresses
_ADDR           = 0x68   # AD0=GND
_REG_PWR_MGMT_1 = 0x6B   # 0x6B — NOT 0x68!
_REG_ACCEL_XOUT = 0x3B   # 0x3B — NOT 0x38!
_REG_GYRO_XOUT  = 0x43

# Scale factors
_ACCEL_SCALE = 16384.0   # ±2g → 16384 LSB/g
_GYRO_SCALE  = 131.0     # ±250°/s → 131 LSB/(°/s)

# Complementary filter
_ALPHA = 0.98


class MPU6050:
    """Thread-safe MPU-6050 driver with complementary filter."""

    def __init__(self, bus: int = 1, addr: int = _ADDR, hz: float = 50.0):
        self._addr = addr
        self._hz   = hz
        self._dt   = 1.0 / hz
        self._lock = threading.Lock()
        self._data = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                      "ax": 0.0, "ay": 0.0, "az": 0.0}
        self._running = False
        self._thread: threading.Thread | None = None

        if _SMBUS_AVAILABLE:
            self._bus = smbus2.SMBus(bus)
            self._wake()
            log.info("[MPU6050] Ready on I2C bus %d addr 0x%02X", bus, addr)
        else:
            self._bus = None
            log.warning("[MPU6050] smbus2 missing — returning zeros")

    def _wake(self) -> None:
        """Clear sleep bit to wake MPU-6050."""
        self._bus.write_byte_data(self._addr, _REG_PWR_MGMT_1, 0x00)
        time.sleep(0.1)

    def _read_raw(self) -> tuple:
        """Read 14 bytes from ACCEL_XOUT_H onward."""
        raw = self._bus.read_i2c_block_data(self._addr, _REG_ACCEL_XOUT, 14)

        def to_int16(high, low):
            val = (high << 8) | low
            return val - 65536 if val >= 32768 else val

        ax = to_int16(raw[0],  raw[1])  / _ACCEL_SCALE
        ay = to_int16(raw[2],  raw[3])  / _ACCEL_SCALE
        az = to_int16(raw[4],  raw[5])  / _ACCEL_SCALE
        # raw[6], raw[7] = temperature (skip)
        gx = to_int16(raw[8],  raw[9])  / _GYRO_SCALE
        gy = to_int16(raw[10], raw[11]) / _GYRO_SCALE
        gz = to_int16(raw[12], raw[13]) / _GYRO_SCALE
        return ax, ay, az, gx, gy, gz

    def _loop(self) -> None:
        roll = pitch = yaw = 0.0
        while self._running:
            t0 = time.monotonic()
            try:
                ax, ay, az, gx, gy, gz = self._read_raw()

                accel_roll  = math.degrees(math.atan2(ay, az))
                accel_pitch = math.degrees(math.atan2(-ax, az))

                roll  = _ALPHA * (roll  + gx * self._dt) + (1 - _ALPHA) * accel_roll
                pitch = _ALPHA * (pitch + gy * self._dt) + (1 - _ALPHA) * accel_pitch
                yaw  += gz * self._dt

                with self._lock:
                    self._data = {
                        "roll": roll, "pitch": pitch, "yaw": yaw,
                        "ax": ax, "ay": ay, "az": az,
                    }
            except Exception as e:
                log.error("[MPU6050] Read error: %s", e)

            elapsed = time.monotonic() - t0
            sleep_t = self._dt - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    def start(self) -> None:
        """Start background reading thread."""
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="mpu6050")
        self._thread.start()

    def read(self) -> dict:
        """Return latest IMU reading (thread-safe)."""
        with self._lock:
            return dict(self._data)

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._bus:
            self._bus.close()
```

**Verify on Pi:**
```bash
uv add smbus2
uv run python -c "
from src.drivers.mpu6050_imu import MPU6050
import time
imu = MPU6050()
imu.start()
time.sleep(0.5)
print(imu.read())
imu.stop()
"
```

---

## Part 2: 🎮 Gyro Game — Tilt-to-Control

Tilt the Arduino Nano (or the robot body) to control a ball on screen. This also serves as an excellent sensor calibration tool!

### Install dependencies

```bash
uv add pygame pyserial
```

### Full Game Code

Create `sim/gyro_game.py`:

```python
# sim/gyro_game.py
"""
Gyro Game — control a ball by tilting the MPU-6050!

Tilt right  → ball moves right
Tilt forward (pitch forward) → ball moves up
Collect yellow stars, avoid red walls.

Run:
    uv run python sim/gyro_game.py --port COM3
    uv run python sim/gyro_game.py --port /dev/ttyUSB0

Controls:
    R   = reset ball to center
    ESC = quit
"""

import argparse
import math
import random
import sys
import time

import pygame

sys.path.insert(0, ".")
from sim.imu_serial_reader import IMUSerialReader

# ── Constants ────────────────────────────────────────────────────────────────
WIDTH, HEIGHT = 800, 600
FPS           = 50
BALL_RADIUS   = 18
SENSITIVITY   = 4.0    # degrees of tilt → pixels/frame of acceleration
FRICTION      = 0.92   # velocity decay per frame
NUM_STARS     = 8
NUM_WALLS     = 6

# ── Colors ──────────────────────────────────────────────────────────────────
BG_COLOR     = (15,  15,  40)
BALL_COLOR   = (80, 160, 255)
WALL_COLOR   = (220,  60,  60)
STAR_COLOR   = (255, 215,   0)
TEXT_COLOR   = (220, 220, 220)
HUD_BG       = (30,  30,  60)


class Star:
    def __init__(self, width: int, height: int):
        self.r = 12
        self.respawn(width, height)

    def respawn(self, width: int, height: int) -> None:
        margin = 60
        self.x = random.randint(margin, width  - margin)
        self.y = random.randint(margin, height - margin)
        self.collected = False

    def draw(self, surface: pygame.Surface) -> None:
        if not self.collected:
            pygame.draw.circle(surface, STAR_COLOR, (int(self.x), int(self.y)), self.r)
            pygame.draw.circle(surface, (255, 255, 255), (int(self.x), int(self.y)), self.r, 2)


class Wall:
    def __init__(self, width: int, height: int):
        self.respawn(width, height)

    def respawn(self, width: int, height: int) -> None:
        margin = 100
        self.x = random.randint(margin, width  - margin - 100)
        self.y = random.randint(margin, height - margin - 20)
        self.w = random.randint(60, 160)
        self.h = random.randint(15, 30)
        self.rect = pygame.Rect(self.x, self.y, self.w, self.h)

    def draw(self, surface: pygame.Surface) -> None:
        pygame.draw.rect(surface, WALL_COLOR, self.rect, border_radius=4)


def main(port: str) -> None:
    reader = IMUSerialReader(port=port)
    reader.start()

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("🏐 Wrecking Ball Gyro Game")
    clock  = pygame.time.Clock()
    font_l = pygame.font.SysFont("monospace", 20, bold=True)
    font_s = pygame.font.SysFont("monospace", 15)

    # Ball state
    bx, by = float(WIDTH // 2), float(HEIGHT // 2)
    vx, vy = 0.0, 0.0

    # Game objects
    stars = [Star(WIDTH, HEIGHT) for _ in range(NUM_STARS)]
    walls = [Wall(WIDTH, HEIGHT) for _ in range(NUM_WALLS)]
    score = 0
    high_score = 0

    running = True
    while running:
        clock.tick(FPS)

        # ── Events ──────────────────────────────────────────────────────────
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_r:
                    bx, by = float(WIDTH // 2), float(HEIGHT // 2)
                    vx, vy = 0.0, 0.0

        # ── IMU Input ────────────────────────────────────────────────────────
        imu = reader.latest
        roll  = imu["roll"]    # positive = tilt right  → move right
        pitch = imu["pitch"]   # positive = tilt forward → move up

        # Deadband ±2°
        ax_input = roll  if abs(roll)  > 2.0 else 0.0
        ay_input = -pitch if abs(pitch) > 2.0 else 0.0  # invert: pitch forward = up on screen

        vx += ax_input * SENSITIVITY * 0.1
        vy += ay_input * SENSITIVITY * 0.1

        vx *= FRICTION
        vy *= FRICTION

        bx += vx
        by += vy

        # ── Wall collisions ───────────────────────────────────────────────────
        for wall in walls:
            ball_rect = pygame.Rect(bx - BALL_RADIUS, by - BALL_RADIUS,
                                    BALL_RADIUS * 2, BALL_RADIUS * 2)
            if ball_rect.colliderect(wall.rect):
                vx *= -0.5
                vy *= -0.5
                bx += vx * 2
                by += vy * 2

        # ── Boundary bounce ──────────────────────────────────────────────────
        if bx < BALL_RADIUS:
            bx = BALL_RADIUS; vx = abs(vx) * 0.6
        if bx > WIDTH - BALL_RADIUS:
            bx = WIDTH - BALL_RADIUS; vx = -abs(vx) * 0.6
        if by < BALL_RADIUS:
            by = BALL_RADIUS; vy = abs(vy) * 0.6
        if by > HEIGHT - BALL_RADIUS:
            by = HEIGHT - BALL_RADIUS; vy = -abs(vy) * 0.6

        # ── Star collection ───────────────────────────────────────────────────
        for star in stars:
            if not star.collected:
                dist = math.hypot(bx - star.x, by - star.y)
                if dist < BALL_RADIUS + star.r:
                    star.collected = True
                    score += 10
                    high_score = max(high_score, score)

        # Respawn collected stars
        if all(s.collected for s in stars):
            stars = [Star(WIDTH, HEIGHT) for _ in range(NUM_STARS)]

        # ── Draw ─────────────────────────────────────────────────────────────
        screen.fill(BG_COLOR)

        for wall in walls:
            wall.draw(screen)

        for star in stars:
            star.draw(screen)

        # Ball with glow effect
        for r_offset in [6, 3, 0]:
            alpha_surf = pygame.Surface((BALL_RADIUS * 2 + r_offset * 2,) * 2, pygame.SRCALPHA)
            glow_col = (*BALL_COLOR, 50 if r_offset > 0 else 255)
            pygame.draw.circle(alpha_surf, glow_col,
                               (BALL_RADIUS + r_offset,) * 2, BALL_RADIUS + r_offset)
            screen.blit(alpha_surf, (int(bx) - BALL_RADIUS - r_offset,
                                     int(by) - BALL_RADIUS - r_offset))

        # ── HUD ──────────────────────────────────────────────────────────────
        hud_lines = [
            f"Roll:  {roll:+7.1f}°",
            f"Pitch: {pitch:+7.1f}°",
            f"Score: {score}  Best: {high_score}",
            "R=reset  ESC=quit",
        ]
        pygame.draw.rect(screen, HUD_BG, (8, 8, 200, 90), border_radius=8)
        for i, line in enumerate(hud_lines):
            col = TEXT_COLOR if i < 2 else (180, 220, 180) if i == 2 else (150, 150, 150)
            txt = font_s.render(line, True, col)
            screen.blit(txt, (16, 14 + i * 20))

        pygame.display.flip()

    pygame.quit()
    reader.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Gyro Tilt Game")
    parser.add_argument("--port", default="COM3", help="Arduino serial port")
    args = parser.parse_args()
    main(args.port)
```

**Run:** `uv run python sim/gyro_game.py --port COM3`

> [!TIP]
> The gyro game is perfect for testing sensor calibration. If the ball drifts when the sensor is flat, you need to add a gyro bias calibration step (average 100 readings at startup and subtract).

---

## Part 3: 🔴🟡 Cone Detection Testing

### 3.1 Cone Color Ranges (HSV)

Standard Indian traffic cone colors (tune at venue for different lighting):

```python
import numpy as np

# Red cones — two ranges because red wraps around 0° in HSV
RED_LOWER_1 = np.array([0,   120,  70])
RED_UPPER_1 = np.array([10,  255, 255])
RED_LOWER_2 = np.array([170, 120,  70])
RED_UPPER_2 = np.array([180, 255, 255])

# Yellow cones
YELLOW_LOWER = np.array([20, 100, 100])
YELLOW_UPPER = np.array([35, 255, 255])
```

### 3.2 Live Cone Detection Test

Create `tests/test_cone_detection_live.py`:

```python
# tests/test_cone_detection_live.py
"""
Live cone detection test with webcam.

Controls:
    C = toggle HSV calibration trackbars
    S = save current frame as PNG
    Q = quit

Run:
    uv run python tests/test_cone_detection_live.py
    uv run python tests/test_cone_detection_live.py --cam 1  # second camera
"""

import argparse
import sys
import time
import cv2
import numpy as np

# Default HSV ranges
RED_LOWER_1  = np.array([0,   120,  70])
RED_UPPER_1  = np.array([10,  255, 255])
RED_LOWER_2  = np.array([170, 120,  70])
RED_UPPER_2  = np.array([180, 255, 255])
YELLOW_LOWER = np.array([20,  100, 100])
YELLOW_UPPER = np.array([35,  255, 255])

CONE_REAL_HEIGHT_MM = 750   # standard Indian traffic cone
FOCAL_LENGTH_PX     = 600   # calibrate with calibrate_cone_distance.py


def detect_cones(frame: np.ndarray) -> list[dict]:
    """Detect red and yellow cones in a BGR frame."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h, w = frame.shape[:2]
    cones = []

    # Red mask (two ranges combined)
    mask_r1 = cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1)
    mask_r2 = cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2)
    mask_red = cv2.bitwise_or(mask_r1, mask_r2)

    # Yellow mask
    mask_yellow = cv2.inRange(hsv, YELLOW_LOWER, YELLOW_UPPER)

    for color, mask in [("red", mask_red), ("yellow", mask_yellow)]:
        # Morphological cleanup
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 500:   # ignore tiny blobs
                continue

            x, y, cw, ch = cv2.boundingRect(cnt)
            # Cone should be taller than wide
            if ch < cw * 0.8:
                continue

            cx_norm = (x + cw / 2) / w * 2 - 1   # normalize -1 to +1
            cy_norm = (y + ch / 2) / h * 2 - 1

            dist_m = (CONE_REAL_HEIGHT_MM * FOCAL_LENGTH_PX) / (ch * 1000) if ch > 0 else 0.0

            cones.append({
                "color":    color,
                "cx":       cx_norm,
                "cy":       cy_norm,
                "area":     area,
                "bbox":     (x, y, cw, ch),
                "dist_m":   round(dist_m, 2),
            })
            print(f"[CONE] {color.upper():6s}  cx={cx_norm:+.2f}  dist={dist_m:.2f}m  area={int(area)}")

    return cones


def draw_cones(frame: np.ndarray, cones: list[dict]) -> np.ndarray:
    out = frame.copy()
    for c in cones:
        x, y, cw, ch = c["bbox"]
        color_bgr = (0, 0, 220) if c["color"] == "red" else (0, 215, 255)
        cv2.rectangle(out, (x, y), (x + cw, y + ch), color_bgr, 2)
        label = f"{c['color']} {c['dist_m']:.1f}m"
        cv2.putText(out, label, (x, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color_bgr, 2)

    # Center line
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (100, 100, 100), 1)

    # Gap center
    red_cones    = [c for c in cones if c["color"] == "red"]
    yellow_cones = [c for c in cones if c["color"] == "yellow"]
    if red_cones and yellow_cones:
        gap_cx = (red_cones[0]["cx"] + yellow_cones[0]["cx"]) / 2
        gap_x  = int((gap_cx + 1) / 2 * w)
        cv2.circle(out, (gap_x, h // 2), 10, (0, 255, 0), -1)
        cv2.putText(out, f"GAP: {gap_cx:+.2f}", (gap_x - 40, h // 2 - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    return out


def main(cam_id: int) -> None:
    cap = cv2.VideoCapture(cam_id)
    if not cap.isOpened():
        print(f"[ERROR] Cannot open camera {cam_id}")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print("Cone detection running. Controls: C=calibrate  S=save  Q=quit")
    frame_count = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[WARN] Frame drop"); continue

        cones = detect_cones(frame)
        display = draw_cones(frame, cones)

        # FPS counter
        frame_count += 1
        cv2.putText(display, f"Cones: {len(cones)}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)

        cv2.imshow("Cone Detection", display)
        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break
        elif key == ord("s"):
            fname = f"cone_frame_{int(time.time())}.png"
            cv2.imwrite(fname, frame)
            print(f"[SAVED] {fname}")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cam", type=int, default=0, help="Camera index")
    args = parser.parse_args()
    main(args.cam)
```

**Run:** `uv run python tests/test_cone_detection_live.py`

### 3.3 Cone Distance Calibration

Create `tests/calibrate_cone_distance.py`:

```python
# tests/calibrate_cone_distance.py
"""
Calibrate the focal length for cone distance estimation.

1. Place a cone exactly 1.0 m from the camera.
2. Run this script.
3. Press C to capture → focal length is calculated and saved.

Run:
    uv run python tests/calibrate_cone_distance.py
"""

import json
import os
import sys
import cv2
import numpy as np

KNOWN_DISTANCE_M = 1.0
CONE_HEIGHT_MM   = 750

RED_LOWER_1  = np.array([0,   120,  70])
RED_UPPER_1  = np.array([10,  255, 255])
RED_LOWER_2  = np.array([170, 120,  70])
RED_UPPER_2  = np.array([180, 255, 255])


def find_largest_red_cone(frame: np.ndarray) -> int | None:
    """Return pixel height of the largest red cone in frame, or None."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    m1  = cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1)
    m2  = cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2)
    mask = cv2.bitwise_or(m1, m2)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=2)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    largest = max(contours, key=cv2.contourArea)
    _, _, _, ch = cv2.boundingRect(largest)
    return ch


def main() -> None:
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("[ERROR] Cannot open camera"); sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print(f"Place a RED cone exactly {KNOWN_DISTANCE_M:.1f}m from the camera.")
    print("Press C to calibrate, Q to quit.")

    while True:
        ret, frame = cap.read()
        if not ret: continue

        ch = find_largest_red_cone(frame)
        label = f"Cone height: {ch}px" if ch else "No red cone found"
        cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 0), 2)
        cv2.putText(frame, "C=calibrate  Q=quit", (10, 460), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        cv2.imshow("Calibration", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("c"):
            if ch and ch > 0:
                focal = (ch * KNOWN_DISTANCE_M * 1000) / CONE_HEIGHT_MM
                print(f"\n✅ Calibrated! Cone height={ch}px → FOCAL_LENGTH_PX = {focal:.1f}")
                os.makedirs("config", exist_ok=True)
                with open("config/cone_calibration.json", "w") as f:
                    json.dump({"focal_length_px": focal, "cone_height_mm": CONE_HEIGHT_MM,
                               "calibrated_at_m": KNOWN_DISTANCE_M}, f, indent=2)
                print("Saved to config/cone_calibration.json")
            else:
                print("[WARN] No red cone detected — point camera at a red cone!")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
```

---

## Part 4: 🎛️ FlySky FS-i6X RC Controller Integration

### 4.1 What You Have

| Item | Details |
|------|---------|
| Transmitter | FlySky FS-i6X (10 channels) |
| Receiver | FS-iA6B or FS-iA10B |
| Protocol | iBUS (single-wire serial, 115200 baud) |
| Connection to Pi | iBUS port → Pi GPIO 15 (UART RX) |

### 4.2 Enable iBUS on the Transmitter

1. Power on the FS-i6X transmitter
2. Hold OK button to enter menu
3. Go to **System** → **RX Setup** → **iA6B** (or your receiver model)
4. Set **Output mode** to **iBUS** (not PPM or SBUS)
5. Save and exit

### 4.3 Raspberry Pi UART Setup

```bash
# 1. Add to /boot/config.txt (or /boot/firmware/config.txt on Pi 5):
sudo nano /boot/config.txt
# Add these lines:
#   enable_uart=1
#   dtoverlay=disable-bt

# 2. Disable serial login console (free up UART):
sudo raspi-config
# → Interface Options → Serial Port
# → "Login shell accessible over serial?" → No
# → "Serial port hardware enabled?" → Yes

# 3. Reboot
sudo reboot

# 4. Verify UART is free:
ls /dev/ttyS0   # should exist
# If using Pi 4/5, might be /dev/ttyAMA0 or /dev/serial0
```

### 4.4 Wire the Receiver

```
FS-iA6B Receiver iBUS port:
  Signal (white) → Pi GPIO 15 (Pin 10, UART RX)
  VCC (red)      → Pi 5V (Pin 2) or 5V from BEC
  GND (black)    → Pi GND (Pin 6)

Note: The iBUS port is usually the rightmost servo port labeled "iB"
      or a dedicated port on the FS-iA10B.
```

### 4.5 FlySky iBUS Python Driver

Create `src/drivers/flysky_ibus.py`:

```python
# src/drivers/flysky_ibus.py
"""
FlySky FS-i6X iBUS receiver driver for Raspberry Pi.

Reads 20-byte iBUS packets from /dev/ttyS0 at 115200 baud.
Packet format:
  Byte 0:    0x20  (length = 32, but packet is 20 bytes in some versions)
  Byte 1:    0x40  (command)
  Bytes 2-21: 10 channels × 2 bytes little-endian (1000–2000 µs each)
  Bytes 20-21: checksum (0xFFFF - sum of bytes 0-19)

Channel mapping (FS-i6X default):
  CH1: Right stick X  (aileron)   → ballast steer
  CH2: Right stick Y  (elevator)  → not used (ground robot)
  CH3: Left  stick Y  (throttle)  → drive power
  CH4: Left  stick X  (rudder)    → not used
  CH5: SWA 3-pos switch           → mode (1000=MANUAL / 1500=AUTO / 2000=JARVIS)
  CH6: SWB 2-pos switch           → kill arm/disarm
  CH9: VRA (left knob)            → speed limit
  CH10: VRB (right knob)          → steer sensitivity

Install: uv add pyserial
"""

import threading
import time
import logging

try:
    import serial
    _SERIAL_AVAILABLE = True
except ImportError:
    _SERIAL_AVAILABLE = False
    print("[FlySky] pyserial not installed. Run: uv add pyserial")

log = logging.getLogger(__name__)

IBUS_HEADER = (0x20, 0x40)
IBUS_PACKET_LEN = 32          # full packet with checksum
NUM_CHANNELS = 10
CH_MID = 1500
CH_MIN = 1000
CH_MAX = 2000


class FlySkyIBUS:
    """Thread-safe FlySky FS-i6X iBUS receiver driver."""

    def __init__(self, port: str = "/dev/ttyS0", baud: int = 115200):
        self._port = port
        self._baud = baud
        self._channels = [CH_MID] * NUM_CHANNELS
        self._lock     = threading.Lock()
        self._running  = False
        self._thread: threading.Thread | None = None
        self._ser = None
        self._packet_count = 0
        self._error_count  = 0

    # ── Lifecycle ────────────────────────────────────────────────────────────
    def start(self) -> None:
        if not _SERIAL_AVAILABLE:
            log.error("[FlySky] pyserial not installed — cannot start")
            return
        self._ser = serial.Serial(self._port, self._baud, timeout=0.1)
        self._running = True
        self._thread  = threading.Thread(target=self._run, daemon=True, name="flysky-ibus")
        self._thread.start()
        log.info("[FlySky] Started on %s at %d baud", self._port, self._baud)

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._ser:
            self._ser.close()
        log.info("[FlySky] Stopped. Packets: %d, Errors: %d",
                 self._packet_count, self._error_count)

    # ── Background reader ─────────────────────────────────────────────────────
    def _run(self) -> None:
        buf = bytearray()
        while self._running:
            try:
                chunk = self._ser.read(32)
                if chunk:
                    buf.extend(chunk)
                    # Find valid packet header in buffer
                    while len(buf) >= IBUS_PACKET_LEN:
                        # Find header 0x20 0x40
                        idx = -1
                        for i in range(len(buf) - 1):
                            if buf[i] == 0x20 and buf[i + 1] == 0x40:
                                idx = i
                                break
                        if idx < 0:
                            buf.clear()
                            break
                        if idx > 0:
                            del buf[:idx]  # skip bytes before header
                        if len(buf) < IBUS_PACKET_LEN:
                            break
                        pkt = buf[:IBUS_PACKET_LEN]
                        del buf[:IBUS_PACKET_LEN]
                        if self._validate(pkt):
                            self._parse(pkt)
                            self._packet_count += 1
                        else:
                            self._error_count += 1
            except Exception as e:
                log.error("[FlySky] Serial error: %s", e)
                time.sleep(0.05)

    def _validate(self, pkt: bytearray) -> bool:
        """Verify iBUS checksum: 0xFFFF - sum(bytes[0:28])."""
        checksum = 0xFFFF - sum(pkt[:28])
        received = pkt[28] | (pkt[29] << 8)
        return (checksum & 0xFFFF) == received

    def _parse(self, pkt: bytearray) -> None:
        """Extract 10 channel values from packet bytes 2–21."""
        channels = []
        for i in range(NUM_CHANNELS):
            lo = pkt[2 + i * 2]
            hi = pkt[3 + i * 2]
            val = lo | (hi << 8)
            val = max(CH_MIN, min(CH_MAX, val))
            channels.append(val)
        with self._lock:
            self._channels = channels

    # ── Public API ───────────────────────────────────────────────────────────
    def get_channels(self) -> dict:
        """Return all 10 channels as dict (CH1–CH10, values 1000–2000)."""
        with self._lock:
            ch = self._channels[:]
        return {f"ch{i + 1}": ch[i] for i in range(NUM_CHANNELS)}

    @staticmethod
    def normalize(raw: int) -> float:
        """Map 1000–2000 → -1.0 to +1.0."""
        return (raw - CH_MID) / (CH_MAX - CH_MID)

    def get_drive_command(self) -> tuple[float, float]:
        """
        Return (power, steer) both in -1.0 to +1.0.

        power: CH3 (left stick Y / throttle)
        steer: CH1 (right stick X / aileron)
        """
        ch = self.get_channels()
        power = self.normalize(ch["ch3"])
        steer = self.normalize(ch["ch1"])

        # Apply small dead-band to sticks
        if abs(power) < 0.05: power = 0.0
        if abs(steer) < 0.05: steer = 0.0

        return power, steer

    def get_mode(self) -> str:
        """
        CH5 (SWA, 3-position):
          1000 = MANUAL
          1500 = AUTO
          2000 = JARVIS
        """
        ch = self.get_channels()
        val = ch["ch5"]
        if val < 1200:   return "MANUAL"
        elif val < 1700: return "AUTO"
        else:            return "JARVIS"

    def is_kill_armed(self) -> bool:
        """CH6 (SWB) > 1700 → kill switch armed."""
        ch = self.get_channels()
        return ch["ch6"] > 1700

    def get_speed_limit(self) -> float:
        """CH9 (VRA knob) → speed limit 0.3 to 1.0."""
        ch = self.get_channels()
        return 0.3 + self.normalize(ch["ch9"]) * 0.35 + 0.35  # maps to 0.3–1.0

    @property
    def is_connected(self) -> bool:
        """True if we have received at least one valid packet recently."""
        return self._packet_count > 0


# ── Standalone test ──────────────────────────────────────────────────────────
if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="FlySky iBUS live channel display")
    parser.add_argument("--port", default="/dev/ttyS0", help="Serial port")
    args = parser.parse_args()

    fs = FlySkyIBUS(port=args.port)
    fs.start()
    time.sleep(0.5)

    print("FlySky iBUS live — move sticks to see values. Ctrl+C to stop.\n")
    try:
        while True:
            ch = fs.get_channels()
            power, steer = fs.get_drive_command()
            mode = fs.get_mode()
            kill = "🔴 ARMED" if fs.is_kill_armed() else "🟢 safe"

            print(
                f"\r  CH1={ch['ch1']:4d}  CH2={ch['ch2']:4d}  CH3={ch['ch3']:4d}  "
                f"CH4={ch['ch4']:4d}  CH5={ch['ch5']:4d}  CH6={ch['ch6']:4d}  "
                f"| Power={power:+.2f}  Steer={steer:+.2f}  Mode={mode:6s}  Kill={kill}",
                end=""
            )
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        fs.stop()
        print()
```

**Test:** `uv run python src/drivers/flysky_ibus.py --port /dev/ttyS0`

---

## Part 5: 🍓 Raspberry Pi Deployment Guide

### 5.1 First-Time Pi Setup

```bash
# Flash Raspberry Pi OS Lite (64-bit) using Raspberry Pi Imager
# In Imager settings: hostname=wrecking-ball, SSH=enabled, WiFi credentials

# SSH in (once Pi boots on WiFi)
ssh pi@wrecking-ball.local

# Update OS
sudo apt update && sudo apt upgrade -y

# Install system dependencies
sudo apt install -y \
    git i2c-tools \
    libopencv-dev python3-opencv \
    libatlas-base-dev libjpeg-dev \
    libportaudio2 portaudio19-dev \
    pigpio python3-pigpio

# Enable pigpio daemon (needed for PWM)
sudo systemctl enable pigpiod
sudo systemctl start pigpiod

# Enable I2C
sudo raspi-config
# → Interface Options → I2C → Yes
# → Interface Options → Serial Port → No (login shell), Yes (hardware)
# → Interface Options → Camera → Yes

# Verify I2C (should show 27 for LCD, 68 for MPU-6050)
i2cdetect -y 1

# Install uv
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.bashrc

# Clone project
cd /home/pi
git clone https://github.com/YOUR_REPO/The-Wreckers.git
cd The-Wreckers

# Install Python dependencies
uv sync
```

### 5.2 GPIO Pin Map

| BCM | Physical | Function | Wire Color (suggested) |
|-----|----------|----------|------------------------|
| GPIO 2 | Pin 3 | I2C SDA (MPU-6050 + LCD) | Blue |
| GPIO 3 | Pin 5 | I2C SCL (MPU-6050 + LCD) | Yellow |
| GPIO 12 | Pin 32 | Left Drive PWM | White |
| GPIO 16 | Pin 36 | Left Drive DIR | Green |
| GPIO 13 | Pin 33 | Right Drive PWM | White |
| GPIO 20 | Pin 38 | Right Drive DIR | Green |
| GPIO 18 | Pin 12 | Ballast Motor PWM | Orange |
| GPIO 25 | Pin 22 | Ballast Motor DIR | Brown |
| GPIO 21 | Pin 40 | Kill Switch Button | Red |
| GPIO 15 | Pin 10 | FS-i6X iBUS UART RX | Yellow |
| — | Pin 2 | 5V Power | Red |
| — | Pin 6 | Ground | Black |

> [!WARNING]
> Always connect a 1kΩ resistor in series with the iBUS signal line to protect the Pi's UART.

### 5.3 config/settings.py for Competition

Edit `config/settings.py` on race day:

```python
# ── RACE DAY SETTINGS ──────────────────────────────────────────────────
USE_REAL_HARDWARE = True    # ← MUST be True on Pi
COMPETITION_LOCK  = True    # ← Disables debug overrides
# ──────────────────────────────────────────────────────────────────────
```

### 5.4 Running the Code

```bash
cd /home/pi/The-Wreckers

# ── Hardware verification tests ─────────────────────────────────────────

# 1. Test I2C devices
i2cdetect -y 1
# Expected: address 27 (LCD) and 68 (MPU-6050) visible

# 2. Test MPU-6050
uv run python -c "
from src.drivers.mpu6050_imu import MPU6050
import time
imu = MPU6050()
imu.start()
time.sleep(0.5)
print(imu.read())
imu.stop()
"

# 3. Test LCD display
uv run python -c "
from src.drivers.lcd_driver import LCDDriver
lcd = LCDDriver()
lcd.write_line(0, 'Wrecking Ball')
lcd.write_line(1, 'Ready!')
import time; time.sleep(3)
"

# 4. Test kill switch GPIO
uv run python -c "
from src.kill_switch.kill_switch_monitor import KillSwitchMonitor
import time
k = KillSwitchMonitor(21)
print('Press kill switch button...')
for i in range(20):
    print('Kill pressed:', k.is_pressed)
    time.sleep(0.5)
"

# 5. Test FlySky receiver
uv run python src/drivers/flysky_ibus.py --port /dev/ttyS0

# 6. Test camera
uv run python -c "
import cv2
cap = cv2.VideoCapture(0)
ret, frame = cap.read()
print('Camera OK:', ret, frame.shape if ret else 'FAILED')
cap.release()
"

# ── Run in simulation mode (safe, no hardware) ───────────────────────────
uv run python src/main.py

# ── Run with real hardware ───────────────────────────────────────────────
# (after setting USE_REAL_HARDWARE = True in config/settings.py)
uv run python src/main.py

# ── Run all tests ─────────────────────────────────────────────────────────
uv run pytest tests/ -v

# ── Run 2D track simulation ───────────────────────────────────────────────
uv run python sim/track_sim.py
```

### 5.5 Auto-Start on Boot (systemd)

```bash
# Copy service file
sudo cp wrecking_ball.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable wrecking_ball
sudo systemctl start wrecking_ball

# Monitor logs live
sudo journalctl -u wrecking_ball -f

# Stop robot
sudo systemctl stop wrecking_ball
```

### 5.6 Access Web Control Panel

From your phone (must be on same WiFi as Pi):
```
http://wrecking-ball.local:8000
```

Joystick + live camera + STOP button + kill switch status.

### 5.7 Transfer Code from Windows to Pi

```powershell
# Option 1 — Git (recommended)
# On Windows:
cd C:\Users\HP\Documents\The-Wreckers
git add -A
git commit -m "Competition ready"
git push origin main

# On Pi:
cd /home/pi/The-Wreckers
git pull
uv sync  # update dependencies if pyproject.toml changed

# Option 2 — SCP (direct copy, Windows → Pi)
scp -r C:\Users\HP\Documents\The-Wreckers\src pi@wrecking-ball.local:/home/pi/The-Wreckers/
scp -r C:\Users\HP\Documents\The-Wreckers\config pi@wrecking-ball.local:/home/pi/The-Wreckers/
```

### 5.8 Troubleshooting

| Problem | Diagnosis | Fix |
|---------|-----------|-----|
| I2C device not found | `i2cdetect -y 1` shows blank | Re-enable I2C in `raspi-config`; check wiring |
| Camera fails | `vcgencmd get_camera` shows `not detected` | Re-enable camera in `raspi-config`; check ribbon cable |
| PWM not working | pigpiod not running | `sudo systemctl start pigpiod` |
| iBUS no data | UART not enabled | Disable serial console in `raspi-config`; add `enable_uart=1` to `/boot/config.txt` |
| WiFi drops | Power saving on | `sudo iwconfig wlan0 power off` |
| Bot not auto-starting | Service error | `sudo journalctl -u wrecking_ball -n 100 --no-pager` |
| Wrong Python version | Old Python | `uv python install 3.11`; `uv sync` |

---

## Part 6: 📂 Project File Map

```
The-Wreckers/
├── config/
│   ├── settings.py              ← ALL constants: GPIO pins, physics, speed limits, flags
│   └── cone_calibration.json   ← focal length (created by calibrate_cone_distance.py)
│
├── src/
│   ├── hal/
│   │   └── interface.py         ← Abstract base: set_drive_power, set_ballast_position
│   │
│   ├── drivers/
│   │   ├── sim_driver.py        ← SimDriver: pendulum physics (no hardware needed)
│   │   ├── real_driver.py       ← RealDriver: pigpio PWM to 4 drive motors + ballast
│   │   ├── mpu6050_imu.py       ← MPU-6050 I2C driver (Raspberry Pi, 50Hz, complementary filter)
│   │   ├── lcd_driver.py        ← LCD 16×2 I2C display (RPLCD library)
│   │   └── flysky_ibus.py       ← FlySky FS-i6X iBUS receiver driver  ← NEW in walkthrough
│   │
│   ├── controller/
│   │   ├── ballast_kinematics.py ← lean_angle_rad, yaw_rate, turn_radius formulas
│   │   └── controller.py        ← drive(vy, steer) → set_drive_power + set_ballast_position
│   │
│   ├── safety/
│   │   └── safety_layer.py      ← Tilt limit, emergency stop, watchdog timer
│   │
│   ├── planner/
│   │   └── planner.py           ← Cone perception dict → (vy, steer) tuple
│   │
│   ├── perception/
│   │   ├── perception.py        ← Camera frame → cone detection (HSV masking)
│   │   └── stabilizer.py        ← IMU pitch → affine correction of camera frame
│   │
│   ├── navigator/
│   │   ├── steering_smoother.py  ← Rate-limits ballast commands to ≤0.5 normalized/s
│   │   ├── course_navigator.py   ← Top-level sector FSM (runway→ramp→cone_zone→pendulum)
│   │   ├── sector_runway.py      ← 0–15m at 1.34 m/s, standard cone-following
│   │   ├── sector_ramp.py        ← 15–35m at 0.5 m/s, IMU-aware speed reduction
│   │   ├── sector_cone_zone.py   ← 35–55m at 0.45 m/s, 1.5× steer amplification
│   │   └── sector_pendulum.py    ← 55–75m, stop-and-burst (1.5s wait + 0.8s burst)
│   │
│   ├── api/
│   │   ├── server.py             ← FastAPI: /health /mode /ws/control /ws/camera /ws/kill
│   │   └── websocket_handler.py  ← WebSocket handlers: control, camera stream, kill switch
│   │
│   ├── kill_switch/
│   │   └── kill_switch_monitor.py ← GPIO button + remote WebSocket kill switch
│   │
│   ├── llm_bridge/
│   │   ├── llm_bridge.py         ← JARVIS mode: Gemini Flash (gemini-2.0-flash)
│   │   └── actions.py            ← Allowed LLM actions (fixed list, safety-checked)
│   │
│   └── main.py                   ← Competition entry point, signal handlers, sector FSM
│
├── sim/
│   ├── track_sim.py              ← 2D Matplotlib top-down track animation (PyBullet replacement)
│   ├── imu_visualizer.py         ← 3D tilt box visualizer (Arduino serial → matplotlib)
│   ├── imu_serial_reader.py      ← Parses Arduino ROLL/PITCH/YAW serial output  ← NEW
│   └── gyro_game.py              ← Tilt-controlled ball game (pygame)  ← NEW
│
├── tests/
│   ├── test_sim_driver.py         ← SimDriver physics unit tests
│   ├── test_ballast_kinematics.py ← BallastKinematics math tests
│   ├── test_navigator_v2.py       ← SteeringSmoother, Planner, sector sequence tests
│   ├── test_integration.py        ← End-to-end: 60s navigator run, stabilizer, imports
│   ├── test_cone_detection_live.py ← Live webcam cone detection test  ← NEW
│   ├── calibrate_cone_distance.py  ← Focal length calibration tool  ← NEW
│   └── test_flysky.py              ← FlySky channel display (use flysky_ibus.py --port)
│
├── web/
│   └── index.html                ← Phone control app: joystick + camera + kill status pill
│
├── new_design/
│   ├── sphere_robot_prototype_documentation.md  ← Full design spec
│   └── DESIGN_SUMMARY.md                        ← Quick reference card
│
├── phases/                       ← Step-by-step build guides (Phases 1–13)
├── wrecking_ball.service         ← systemd auto-start service for Raspberry Pi
├── WALKTHROUGH.md                ← THIS FILE
├── README.md                     ← Quick start
├── competiton_details.md         ← Techfest 2026-27 rules
└── pyproject.toml                ← uv project dependencies
```

---

## Part 7: ✅ Testing Checklist

### Unit Tests (run on Windows/PC — no hardware needed)

| Test | Command | Expected |
|------|---------|----------|
| All unit tests | `uv run pytest tests/ -v` | All green ✅ |
| Sim driver physics | `uv run pytest tests/test_sim_driver.py -v` | 5 tests pass |
| Ballast kinematics | `uv run pytest tests/test_ballast_kinematics.py -v` | 4 tests pass |
| Navigation | `uv run pytest tests/test_navigator_v2.py -v` | 5 tests pass |
| Integration | `uv run pytest tests/test_integration.py -v` | 3 tests pass |

### Simulation Tools (PC)

| Tool | Command | Expected |
|------|---------|----------|
| 2D Track simulation | `uv run python sim/track_sim.py` | Ball traverses 75m, 4 sector colors |
| IMU visualizer | `uv run python sim/imu_visualizer.py --port COM3` | 3D box tilts when you tilt Arduino |
| Gyro game | `uv run python sim/gyro_game.py --port COM3` | Ball moves with tilt |
| Main (sim mode) | `uv run python src/main.py` | Sector transitions logged, 60s no crash |

### Hardware Tests (on Raspberry Pi)

| Test | Command | Expected |
|------|---------|----------|
| I2C scan | `i2cdetect -y 1` | Shows `27` (LCD) and `68` (MPU-6050) |
| IMU read | see §5.4 | Roll/pitch/yaw values update |
| LCD test | see §5.4 | Text appears on LCD |
| Kill switch | see §5.4 | Prints True when button pressed |
| Camera | see §5.4 | Returns 480×640×3 frame |
| FlySky | `uv run python src/drivers/flysky_ibus.py --port /dev/ttyS0` | Channel values change with sticks |
| Cone detection | `uv run python tests/test_cone_detection_live.py` | Red/yellow boxes drawn on cones |
| Full robot (sim) | `uv run python src/main.py` | Runs, no crash |
| Full robot (real) | set `USE_REAL_HARDWARE=True`, then `uv run python src/main.py` | Motors spin, LCD shows mode |
| Web panel | Open `http://wrecking-ball.local:8000` on phone | Joystick + camera + kill pill visible |

### Competition Day Verification

| Check | How |
|-------|-----|
| Kill switch demo | Press physical button → robot stops; disconnect remote WS → robot stops |
| Autonomous 5m test | Put in AUTO mode → robot moves, follows cones for 5m without joystick |
| Camera 6-in limit | Measure boom arch protrusion from shell surface (must be ≤ 6 in = 4.4 in ✓) |
| Battery voltage | LCD shows battery voltage > 10.5V before run |
| systemd auto-start | Reboot Pi → robot code starts automatically |

---

> 🏆 **Good luck at Techfest 2026-27!** The prize is ₹2,50,000 — go win it!
>
> *Built by Team The Wreckers — virtual-first, competition-ready.*

