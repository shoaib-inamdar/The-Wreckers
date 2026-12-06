"""
config/settings.py — Wrecking Ball Robot Configuration
========================================================
All physical constants, GPIO pin assignments, and runtime flags.
Chain-drive + ballast-steering design (new design, Nov 2026).

On race day: set COMPETITION_LOCK = True and USE_REAL_HARDWARE = True
⚠️  Do NOT commit True values to git — keep False for development.
"""

import math

# ============================================================
# COMPETITION MODE FLAGS
# ============================================================
COMPETITION_LOCK  = False   # True = joystick override disabled on race day
USE_REAL_HARDWARE = False   # True on Raspberry Pi, False for simulation

# ── New robot physical constants ──────────────────────────────────────────────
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
WATCHDOG_MS         = 300       # milliseconds — watchdog timeout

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
