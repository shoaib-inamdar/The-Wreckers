# 🏐 Wrecking Ball

**Team The Wreckers · Techfest 2026-27 Wrecking Ball Challenge · IIT Bombay**

An autonomous spherical robot — 671 mm shell, chain-drive + ballast steering — built to race a 75 m obstacle course.

---

## 🏗️ Robot Design

| Parameter | Value |
|-----------|-------|
| Shell diameter | 671 mm (26.4 in) |
| Total mass (est.) | 41.7 kg |
| Drive | 4 DC motors → chains (7:1) → 2 sprocket plates → shell |
| Steering | Lead-screw ballast block ±3.5 in → CoG shift → lean → turn |
| Min turn radius | ~2.5 m (must be moving forward to steer) |
| Cruise speed | ~1.34 m/s |
| Cameras | 2 webcams on boom arch at ±45° from sphere top |
| IMU | MPU-6050 (I2C on Pi; also via Arduino Nano for PC dev) |
| RC Controller | FlySky FS-i6X (iBUS protocol via UART) |
| Brain | Raspberry Pi 4B |
| Display | LCD 16×2 (I2C) |

> **Design note:** The original 3-omni-wheel design was replaced in November 2026
> with the chain-drive + ballast steering system described above.
> See [`new_design/DESIGN_SUMMARY.md`](new_design/DESIGN_SUMMARY.md) for full specs.

---

## 🎮 Three Modes

| Mode | How it works |
|------|-------------|
| **AUTO** | Camera → cone detection → Planner → ballast steering (fully autonomous) |
| **JARVIS** | Voice → phone → Gemini Flash (gemini-2.0-flash) → robot actions |
| **MANUAL** | FlySky FS-i6X RC sticks → direct drive + ballast control |

All modes pass through one **Safety Layer** (tilt limit + watchdog) and a **hardware kill switch**.

---

## 🚀 Quick Start

### On PC (simulation — no hardware needed)

```bash
# 1. Clone
git clone https://github.com/YOUR_REPO/The-Wreckers.git
cd The-Wreckers

# 2. Install (requires uv)
uv sync

# 3. Run 2D track simulation
uv run python sim/track_sim.py

# 4. Run all tests
uv run pytest tests/ -v

# 5. Run main (simulation mode)
uv run python src/main.py
```

### On Raspberry Pi (real hardware)

```bash
# After setting USE_REAL_HARDWARE = True in config/settings.py:
uv run python src/main.py
```

### Web control panel (phone)

```
http://wrecking-ball.local:8000
```

Joystick + live camera stream + kill switch status.

---

## 📂 Key Files

| File | Purpose |
|------|---------|
| `config/settings.py` | All constants (GPIO pins, physics, speed limits, flags) |
| `src/main.py` | Competition entry point with signal handlers |
| `src/hal/interface.py` | HAL API: `set_drive_power()` + `set_ballast_position()` |
| `src/drivers/sim_driver.py` | Simulation: pendulum + ballast physics |
| `src/drivers/real_driver.py` | Real hardware: pigpio PWM to 4 motors + ballast |
| `src/drivers/flysky_ibus.py` | FlySky FS-i6X iBUS receiver driver |
| `src/controller/ballast_kinematics.py` | Lean angle → yaw rate math |
| `src/navigator/course_navigator.py` | 75 m course sector FSM |
| `sim/track_sim.py` | 2D Matplotlib track simulation (PyBullet replacement) |
| `sim/imu_visualizer.py` | 3D tilt visualizer (Arduino serial → matplotlib) |
| `sim/gyro_game.py` | Tilt-controlled ball game (pygame) |
| `WALKTHROUGH.md` | **Complete build & test guide ← read this!** |
| `new_design/DESIGN_SUMMARY.md` | Robot design quick-reference |
| `phases/` | Step-by-step build guides (Phases 1–13) |

---

## 🏁 Competition

| Item | Detail |
|------|--------|
| Event | Techfest 2026-27 Wrecking Ball Challenge |
| Venue | IIT Bombay |
| Date | December 16–17, 2026 |
| Course | ~75 m: runway → ramps → cone zone → pendulum |
| Cone rule | RED = right boundary, YELLOW = left boundary |
| Penalty | +5 s per cone contact |
| Kill switch | Wireless emergency kill required (Rule 9, Day 1 inspection) |
| Prize | ₹2,50,000 Rank 1 · ₹1,00,000 Rank 2 |

---

## 🛠️ Three Principles

1. **Safety before speed** — hardware kill switch wins in every mode.
2. **No feature without a test** — `uv run pytest tests/ -v` must be all green.
3. **Every run is logged** — `logs/main.log` captures all sector transitions.

---

## 👥 Team

**Team The Wreckers** — built virtual-first (same code runs in simulation and on the real robot).
