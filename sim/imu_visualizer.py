"""
Real-time MPU-6050 IMU Visualizer
===================================
Reads roll/pitch/yaw from an Arduino Nano (which reads MPU-6050 via I2C)
and displays a live 3D box that tilts in real time.

Arduino sends lines like:  ROLL:12.5,PITCH:-3.2,YAW:0.1

Requirements:
    uv add pyserial matplotlib

Usage:
    1. Upload the companion sketch (see bottom of this file) to your Arduino Nano
    2. Find the COM port in Device Manager (e.g. COM5)
    3. Run:  uv run python sim/imu_visualizer.py COM5
       or:   uv run python sim/imu_visualizer.py COM5 --baud 115200
"""

import sys
import math
import argparse
import threading
import serial
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.animation import FuncAnimation


# ── Shared state (written by serial thread, read by animation) ────────────────
_roll  = 0.0   # degrees, +ve = right side down
_pitch = 0.0   # degrees, +ve = nose down
_yaw   = 0.0   # degrees, integrated from gyro
_lock  = threading.Lock()


# ── Box vertices (unit box centred at origin, aspect 3:1:0.5 for the frame) ───
def _make_box_vertices(lx=0.3, ly=0.6, lz=0.1):
    """Return the 8 corners of a box centred at origin."""
    x, y, z = lx / 2, ly / 2, lz / 2
    return np.array([
        [-x, -y, -z], [+x, -y, -z], [+x, +y, -z], [-x, +y, -z],  # bottom
        [-x, -y, +z], [+x, -y, +z], [+x, +y, +z], [-x, +y, +z],  # top
    ])


_BOX_FACES = [
    [0, 1, 2, 3],   # bottom
    [4, 5, 6, 7],   # top
    [0, 1, 5, 4],   # front
    [2, 3, 7, 6],   # back
    [0, 3, 7, 4],   # left
    [1, 2, 6, 5],   # right
]

_FACE_COLORS = ["#f97316", "#fb923c", "#60a5fa", "#93c5fd", "#34d399", "#6ee7b7"]


def _rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """
    Build a 3×3 rotation matrix from Euler angles (ZYX / yaw-pitch-roll order).
    Same convention as the MPU-6050 output.
    """
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)

    Rz = np.array([[math.cos(y), -math.sin(y), 0],
                   [math.sin(y),  math.cos(y), 0],
                   [0,            0,           1]])

    Ry = np.array([[ math.cos(p), 0, math.sin(p)],
                   [0,            1, 0           ],
                   [-math.sin(p), 0, math.cos(p)]])

    Rx = np.array([[1, 0,           0           ],
                   [0, math.cos(r), -math.sin(r)],
                   [0, math.sin(r),  math.cos(r)]])

    return Rz @ Ry @ Rx


def _serial_reader(port: str, baud: int) -> None:
    """
    Background thread: reads lines from Arduino and updates _roll/_pitch/_yaw.
    Expected line format:  ROLL:12.5,PITCH:-3.2,YAW:0.1
    """
    global _roll, _pitch, _yaw
    print(f"[SERIAL] Opening {port} at {baud} baud…")
    try:
        ser = serial.Serial(port, baud, timeout=1)
        print(f"[SERIAL] Connected to {port}")
    except serial.SerialException as exc:
        print(f"[SERIAL] ERROR: {exc}")
        print("[SERIAL] Running in DEMO mode (no serial data — box will spin slowly)")
        return

    while True:
        try:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line.startswith("ROLL:"):
                continue
            # Parse:  ROLL:12.5,PITCH:-3.2,YAW:0.1
            parts = {}
            for token in line.split(","):
                k, _, v = token.partition(":")
                parts[k.strip()] = float(v.strip())

            with _lock:
                _roll  = parts.get("ROLL",  _roll)
                _pitch = parts.get("PITCH", _pitch)
                _yaw   = parts.get("YAW",   _yaw)

        except (ValueError, KeyError):
            pass   # bad line — skip it
        except serial.SerialException:
            print("[SERIAL] Connection lost.")
            break


def _run_demo_spin() -> None:
    """
    If no serial port is given, slowly spin roll/pitch to demonstrate the
    visualizer without any hardware.
    """
    global _roll, _pitch, _yaw
    import time
    t = 0.0
    while True:
        with _lock:
            _roll  = 30 * math.sin(t * 0.4)
            _pitch = 20 * math.sin(t * 0.25 + 1.0)
            _yaw   = t * 10 % 360
        t += 0.05
        time.sleep(0.05)


def main():
    parser = argparse.ArgumentParser(description="Real-time MPU-6050 IMU visualizer")
    parser.add_argument("port",  nargs="?", default=None,
                        help="Serial port (e.g. COM5 or /dev/ttyUSB0). Omit for demo mode.")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    # Start serial or demo thread
    if args.port:
        t = threading.Thread(target=_serial_reader, args=(args.port, args.baud), daemon=True)
    else:
        print("[VIZ] No port given — running in DEMO mode (slowly spinning box).")
        t = threading.Thread(target=_run_demo_spin, daemon=True)
    t.start()

    # ── Set up the 3D figure ──────────────────────────────────────────────────
    fig = plt.figure(figsize=(9, 7), facecolor="#0d0d0d")
    fig.suptitle("🤖 Wrecking Ball — MPU-6050 Live Tilt", color="white", fontsize=14)

    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#1a1a1a")
    ax.set_xlim(-0.8, 0.8)
    ax.set_ylim(-0.8, 0.8)
    ax.set_zlim(-0.8, 0.8)
    ax.set_xlabel("X", color="#60a5fa")
    ax.set_ylabel("Y", color="#34d399")
    ax.set_zlabel("Z", color="#f97316")
    for spine in ax.spines.values():
        spine.set_color("#333")
    ax.tick_params(colors="#555")

    # Text overlay
    info_text = ax.text2D(0.02, 0.97, "", transform=ax.transAxes,
                          color="white", fontsize=11, va="top", fontfamily="monospace")

    base_verts = _make_box_vertices()
    poly_collection = Poly3DCollection([], alpha=0.85, linewidths=0.5, edgecolors="#ffffff44")
    ax.add_collection3d(poly_collection)

    # Draw world axes (thin reference lines)
    for vec, col, lbl in [([1,0,0],"red","X"), ([0,1,0],"lime","Y"), ([0,0,1],"cyan","Z")]:
        ax.quiver(0, 0, 0, *vec, length=0.75, color=col, linewidth=1.5, alpha=0.4)

    def _update(_frame):
        with _lock:
            roll, pitch, yaw = _roll, _pitch, _yaw

        R = _rotation_matrix(roll, pitch, yaw)
        rotated = (R @ base_verts.T).T

        faces = [[rotated[i] for i in face] for face in _BOX_FACES]
        poly_collection.set_verts(faces)
        poly_collection.set_facecolor(_FACE_COLORS)

        info_text.set_text(
            f"Roll  : {roll:+7.1f}°\n"
            f"Pitch : {pitch:+7.1f}°\n"
            f"Yaw   : {yaw:+7.1f}°"
        )
        return poly_collection, info_text

    ani = FuncAnimation(fig, _update, interval=50, blit=False)  # 20 fps
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()


# =============================================================================
# ARDUINO NANO SKETCH — upload this to your Nano
# =============================================================================
"""
Paste this into the Arduino IDE and upload to your Nano.
Requires the "MPU6050" library by Electronic Cats (install via Library Manager).

#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    while (1);
  }
  Serial.println("MPU6050 ready");
  delay(1000);
}

float roll = 0, pitch = 0, yaw = 0;
unsigned long lastTime = 0;

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Accelerometer angles (degrees)
  float accel_roll  =  atan2((float)ay, (float)az) * 180.0 / PI;
  float accel_pitch =  atan2(-(float)ax, sqrt((float)ay*ay + (float)az*az)) * 180.0 / PI;

  // Gyro rates (degrees/s) — raw / 131 for ±250 dps range
  float gyro_x = (float)gx / 131.0;
  float gyro_y = (float)gy / 131.0;
  float gyro_z = (float)gz / 131.0;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  // Complementary filter: 98% gyro + 2% accel (reduces drift)
  roll  = 0.98 * (roll  + gyro_x * dt) + 0.02 * accel_roll;
  pitch = 0.98 * (pitch + gyro_y * dt) + 0.02 * accel_pitch;
  yaw  += gyro_z * dt;   // pure gyro integration (drifts slowly)

  Serial.print("ROLL:");   Serial.print(roll,  1);
  Serial.print(",PITCH:"); Serial.print(pitch, 1);
  Serial.print(",YAW:");   Serial.println(yaw, 1);

  delay(20);  // 50 Hz
}
"""

