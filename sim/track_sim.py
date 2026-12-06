"""
Wrecking Ball — 2-D top-down Matplotlib track simulation.
Simulates the robot navigating the 75 m Techfest competition track.

Run:
    uv run python sim/track_sim.py
"""

from __future__ import annotations
import sys
import os
import math
import time

import matplotlib
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config.settings import SHELL_RADIUS_M, CRUISE_SPEED_MS
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.controller.ballast_kinematics import BallastKinematics
from src.controller.controller import Controller
from src.navigator.course_navigator import CourseNavigator

# Track geometry
TRACK_LENGTH_M = 75.0
TRACK_WIDTH_M  = 3.0
HALF_W         = TRACK_WIDTH_M / 2.0

SECTOR_BOUNDARIES = [0.0, 15.0, 35.0, 55.0, 75.0]
SECTOR_NAMES      = ["Runway", "Ramp", "Cone Zone", "Pendulum"]
SECTOR_COLORS     = ["#d4f0ff", "#ffe8c0", "#ffd6e0", "#e0d6ff"]

SIM_DURATION_S = 120.0
DT             = 0.05
FPS            = 20


def _build_cones():
    cones = []
    for x in range(0, 76, 3):
        cones.append((x, +HALF_W, "red"))
        cones.append((x, -HALF_W, "yellow"))
    return cones

CONE_LIST = _build_cones()


def make_perception(robot_x: float, robot_y: float, heading_rad: float) -> dict:
    visible_cones = []
    for (cx_w, cy_w, color) in CONE_LIST:
        dx = cx_w - robot_x
        dy = cy_w - robot_y
        ahead   =  dx * math.cos(heading_rad) + dy * math.sin(heading_rad)
        lateral = -dx * math.sin(heading_rad) + dy * math.cos(heading_rad)
        if 0.5 < ahead < 6.0:
            cx_norm = max(-1.0, min(1.0, lateral / 1.5))
            visible_cones.append({
                "color": color, "cx": cx_norm, "cy": 0.5,
                "area": 200.0 / (ahead + 0.1),
            })
    gap_center_x = max(-1.0, min(1.0, -robot_y / HALF_W))
    return {"cones": visible_cones, "gap_center_x": gap_center_x}


class RobotState:
    def __init__(self):
        self.x       = 0.0
        self.y       = 0.0
        self.heading = 0.0
        self.speed   = 0.0

    def step(self, speed: float, yaw_rate: float, dt: float):
        self.speed    = speed
        self.heading += yaw_rate * dt
        self.heading  = max(-math.pi / 3, min(math.pi / 3, self.heading))
        self.x += speed * math.cos(self.heading) * dt
        self.y += speed * math.sin(self.heading) * dt
        if abs(self.y) > HALF_W * 1.1:
            self.y = math.copysign(HALF_W * 1.1, self.y)
            self.heading = -self.heading * 0.5


def build_sim():
    driver     = SimDriver()
    safety     = SafetyLayer(driver)
    controller = Controller(driver, safety)
    navigator  = CourseNavigator(controller, dt=DT)
    robot      = RobotState()
    return driver, controller, navigator, robot, safety


def run():
    driver, controller, navigator, robot, safety = build_sim()
    kin = BallastKinematics()

    sim_time   = [0.0]
    trajectory = {"x": [robot.x], "y": [robot.y]}

    fig, ax = plt.subplots(figsize=(14, 5))
    fig.patch.set_facecolor("#1a1a2e")
    ax.set_facecolor("#1a1a2e")
    ax.set_xlim(-2, TRACK_LENGTH_M + 2)
    ax.set_ylim(-TRACK_WIDTH_M, TRACK_WIDTH_M)
    ax.set_aspect("equal")
    ax.set_xlabel("Distance along track (m)", color="white")
    ax.set_ylabel("Lateral position (m)", color="white")
    ax.tick_params(colors="white")
    for spine in ax.spines.values():
        spine.set_edgecolor("#555577")

    for i, (x0, x1) in enumerate(zip(SECTOR_BOUNDARIES[:-1], SECTOR_BOUNDARIES[1:])):
        ax.axvspan(x0, x1, alpha=0.15, color=SECTOR_COLORS[i], zorder=0)
        ax.text((x0 + x1) / 2, TRACK_WIDTH_M * 0.75, SECTOR_NAMES[i],
                ha="center", va="center", fontsize=8, color="white", alpha=0.7, zorder=1)

    ax.axhline(+HALF_W, color="#888888", linewidth=1, linestyle="--", zorder=1)
    ax.axhline(-HALF_W, color="#888888", linewidth=1, linestyle="--", zorder=1)
    ax.axvline(0, color="#aaffaa", linewidth=1.5, linestyle=":", zorder=1)
    ax.axvline(TRACK_LENGTH_M, color="#ffaaaa", linewidth=1.5, linestyle=":", zorder=1)

    for (cx, cy, color) in CONE_LIST:
        mc = "#ff4444" if color == "red" else "#ffee00"
        ax.plot(cx, cy, "^", markersize=5, color=mc,
                markeredgecolor="black", markeredgewidth=0.3, zorder=2)

    traj_line,   = ax.plot([], [], "-", color="#44aaff", linewidth=1.5, alpha=0.7, zorder=3)
    robot_circle = plt.Circle((robot.x, robot.y), SHELL_RADIUS_M,
                               color="#00ccff", zorder=5, alpha=0.9)
    ax.add_patch(robot_circle)

    steer_arrow_container: list = [None]
    hud_text = ax.text(1, TRACK_WIDTH_M * 0.9, "", color="white", fontsize=9, va="top",
                       zorder=6, bbox=dict(boxstyle="round,pad=0.3",
                                           facecolor="#00000080", edgecolor="none"))

    legend_elements = [
        mpatches.Patch(color="#ff4444", label="Red cone (right wall)"),
        mpatches.Patch(color="#ffee00", label="Yellow cone (left wall)"),
        mpatches.Patch(color="#00ccff", label="Robot"),
        mpatches.Patch(color="#44aaff", label="Trajectory"),
    ]
    ax.legend(handles=legend_elements, loc="upper right",
              facecolor="#1a1a2e", edgecolor="#555577", labelcolor="white", fontsize=7)
    ax.set_title("🏁 Wrecking Ball — 2D Track Simulation", color="white", fontsize=12, pad=10)

    nav_started = [False]

    def _animate(frame_idx: int):
        t = sim_time[0]
        if t > SIM_DURATION_S or robot.x >= TRACK_LENGTH_M:
            return

        if not nav_started[0]:
            navigator.start()
            nav_started[0] = True

        perception = make_perception(robot.x, robot.y, robot.heading)
        imu        = {"pitch": 0.0, "roll": 0.0, "yaw": 0.0}
        sim_frame  = {"perception": perception, "imu": imu}

        # Reset watchdog so safety doesn't block
        safety.last_command_time = time.monotonic()

        status = navigator.update(sim_frame)

        actual_speed = driver.current_speed_ms
        ballast_norm = driver.lean_angle_deg / 8.3  # approx normalise lean to ballast
        actual_yaw   = kin.yaw_rate(actual_speed, ballast_norm)

        robot.step(actual_speed, actual_yaw, DT)
        sim_time[0] += DT

        trajectory["x"].append(robot.x)
        trajectory["y"].append(robot.y)
        traj_line.set_data(trajectory["x"], trajectory["y"])
        robot_circle.set_center((robot.x, robot.y))

        # Steer arrow
        if steer_arrow_container[0] is not None:
            try:
                steer_arrow_container[0].remove()
            except Exception:
                pass
            steer_arrow_container[0] = None

        steer_val = status.get("steer_smooth", 0.0)
        if abs(steer_val) > 0.02:
            arr = ax.annotate(
                "", xy=(robot.x, robot.y + steer_val * 0.8), xytext=(robot.x, robot.y),
                arrowprops=dict(arrowstyle="->", color="#ff9900", lw=2), zorder=7,
            )
            steer_arrow_container[0] = arr

        sector_name = status.get("sector", "?")
        elapsed     = status.get("elapsed", 0.0)
        hud_text.set_text(
            f"t={elapsed:5.1f}s | {sector_name.upper():10s}\n"
            f"x={robot.x:5.1f}m  y={robot.y:+.2f}m\n"
            f"vy={status['vy']:.2f}  steer={steer_val:+.2f}"
        )
        hud_text.set_x(max(1.0, robot.x - 5))
        return (traj_line, robot_circle, hud_text)

    total_frames = int(SIM_DURATION_S / DT)
    anim = FuncAnimation(fig, _animate, frames=total_frames,
                         interval=int(DT * 1000), blit=False, repeat=False)

    plt.tight_layout()
    plt.show()
    return anim


if __name__ == "__main__":
    _anim = run()
