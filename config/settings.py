import math

ARM_ANGLE_DEG=35.26 # degrees from bottom of sphere to wheel contact
                    # 35.26° is the optimal 3-orthogonal angle from the literature

WHEEL_RADIUS_M=0.05 # metres — radius of the omni wheel at the roller contact
                           # Your wheel is 100 mm diameter → radius = 0.05 m    


FRAME_RADIUS_M=0.165 # metres — distance from frame centre to wheel contact on shell
                           # Measure: from centre of triangular frame to centre of wheel hub
                           # This is L in the kinematics formula.

SPHERE_RADIUS_M = 0.350   # metres — 700 mm sphere → 350 mm radius

# ── Wheel angles (do not change — fixed by the triangular layout)
WHEEL_ANGLES_DEG = {
    "B": 90.0,    # back wheel
    "L": 210.0,   # front-left wheel
    "R": 330.0,   # front-right wheel
}

# Precompute sin/cos for each wheel angle (used in kinematics matrix)
WHEEL_ANGLES_RAD = {k: math.radians(v) for k, v in WHEEL_ANGLES_DEG.items()}

# ── Safety limits ─────────────────────────────────────────────────────────────
MAX_SPEED_MS       = 1.0    # m/s — maximum forward speed
MAX_TURN_RATE_RPS  = 1.0    # rad/s — maximum rotation rate
MAX_TILT_DEG       = 45.0   # degrees — emergency stop threshold
WATCHDOG_MS        = 300    # milliseconds — watchdog timeout

# ── Mode flags ────────────────────────────────────────────────────────────────
COMPETITION_LOCK   = False  # set True to disable JARVIS and REMOTE on race day

# ── Display ───────────────────────────────────────────────────────────────────
DISPLAY_WIDTH  = 128   # pixels (SSD1306 OLED)
DISPLAY_HEIGHT = 64    # pixels

USE_REAL_HARDWARE  = False   # set True on Raspberry Pi with real motors + MPU-6050
MPU6050_I2C_ADDR   = 0x68   # default I2C address (AD0 pin low); use 0x69 if AD0 high
MPU6050_I2C_BUS    = 1      # I2C bus number on Raspberry Pi (almost always 1)