"""
Wrecking Ball — 2-D top-down Matplotlib track simulation.

Simulates the robot navigating the 75 m Techfest competition track.
Uses SimDriver for pendulum physics and CourseNavigator for control.

Run:
    uv run python sim/track_sim.py
"""
from __future__ import annotations

import sys
import os
import math

import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation


PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))
)
sys.path.insert(0, PROJECT_ROOT)

from config.settings import SHELL_RADIUS_M, CRUISE_SPEED
from src.drivers.sim_driver import SimDriver
from src.controller.controller import Controller
from src.navigator.course_navigator import CourseNavigator


TRACK_LENGTH_M = 75.0
TRACK_WIDTH_M = 3.0

SECTOR_BOUNDARIES = [0.0, 15.0, 35.0, 55.0, 75.0]

SECTOR_NAMES = [
    "Runway",
    "Ramp",
    "Cone Zone",
    "Pendulum"
]

SECTOR_COLORS = [
    "#d4f0ff",
    "#ffe8c0",
    "#ffd6e0",
    "#e0d6ff"
]

HALF_W = TRACK_WIDTH_M / 2.0


def _build_cones():
    """Generate cone positions along the track."""

    cones = []

    for x in range(0, 76, 3):
        cones.append((x, +HALF_W, "red"))
        cones.append((x, -HALF_W, "yellow"))

    return cones


CONE_LIST = _build_cones()



SIM_DURATION_S = 120.0
DT = 0.05
FPS = 20



def make_perception(
    robot_x: float,
    robot_y: float,
    heading_rad: float
) -> dict:
    """
    Generate synthetic cone perception from robot position.

    Returns normalized cone coordinates and gap centre.
    """

    visible_cones = []

    for (cx_w, cy_w, color) in CONE_LIST:

        dx = cx_w - robot_x
        dy = cy_w - robot_y

       
        ahead = (
            dx * math.cos(heading_rad)
            + dy * math.sin(heading_rad)
        )

        lateral = (
            -dx * math.sin(heading_rad)
            + dy * math.cos(heading_rad)
        )

        if 0.5 < ahead < 6.0:

            cx_norm = max(
                -1.0,
                min(1.0, lateral / HALF_W)
            )

            visible_cones.append({
                "color": color,
                "cx": cx_norm,
                "cy": 0.5,
                "area": 200.0 / (ahead + 0.1)
            })
    gap_center_x = max(
        -1.0,
        min(1.0, -robot_y / HALF_W)
    )

    return {
        "cones": visible_cones,
        "gap_center_x": gap_center_x
    }



class RobotState:
    """Simple 2-D robot kinematic model."""

    def __init__(self):

        self.x = 0.0
        self.y = 0.0

        self.heading = 0.0
        self.speed = 0.0

    def step(
        self,
        speed: float,
        yaw_rate: float,
        dt: float
    ) -> None:
        """Integrate robot position and heading."""

        self.speed = speed

        self.heading += yaw_rate * dt

       
        self.heading = max(
            -math.pi / 3,
            min(math.pi / 3, self.heading)
        )

        
        vx = speed * math.cos(self.heading)
        vy_lat = speed * math.sin(self.heading)

        
        self.x += vx * dt
        self.y += vy_lat * dt
 
        if abs(self.y) > HALF_W * 1.1:

            self.y = math.copysign(
                HALF_W * 1.1,
                self.y
            )

            self.heading = -self.heading * 0.5



def build_sim():
    """Construct simulation objects."""

    driver = SimDriver()

    controller = Controller(driver)

    navigator = CourseNavigator(
        controller,
        dt=DT
    )

    robot = RobotState()

    return driver, controller, navigator, robot


def run():

    driver, controller, navigator, robot = build_sim()

  
    sim_time = [0.0]

    trajectory = {
        "x": [robot.x],
        "y": [robot.y]
    }

    nav_started = [False]

   
    previous_yaw = [None]

    final_status = {}

    

    fig, ax = plt.subplots(figsize=(14, 5))

    fig.patch.set_facecolor("#1a1a2e")
    ax.set_facecolor("#1a1a2e")
    ax.set_xlim(-2, TRACK_LENGTH_M + 2)
    ax.set_ylim(-TRACK_WIDTH_M, TRACK_WIDTH_M)

    ax.set_aspect("equal")

    ax.set_xlabel(
        "Distance along track (m)",
        color="white"
    )

    ax.set_ylabel(
        "Lateral position (m)",
        color="white"
    )

    ax.tick_params(colors="white")

    for spine in ax.spines.values():
        spine.set_edgecolor("#555577")

    

    for i, (x0, x1) in enumerate(
        zip(
            SECTOR_BOUNDARIES[:-1],
            SECTOR_BOUNDARIES[1:]
        )
    ):

        ax.axvspan(
            x0,
            x1,
            alpha=0.15,
            color=SECTOR_COLORS[i],
            zorder=0
        )

        ax.text(
            (x0 + x1) / 2,
            TRACK_WIDTH_M * 0.75,
            SECTOR_NAMES[i],
            ha="center",
            va="center",
            fontsize=8,
            color="white",
            alpha=0.7
        )

    
    ax.axhline(
        +HALF_W,
        color="#888888",
        linewidth=1,
        linestyle="--"
    )

    ax.axhline(
        -HALF_W,
        color="#888888",
        linewidth=1,
        linestyle="--"
    )

    # Start and finish
    ax.axvline(
        0,
        color="#aaffaa",
        linewidth=1.5,
        linestyle=":"
    )

    ax.axvline(
        TRACK_LENGTH_M,
        color="#ffaaaa",
        linewidth=1.5,
        linestyle=":"
    )

    
    for (cx, cy, color) in CONE_LIST:

        marker_color = (
            "#ff4444"
            if color == "red"
            else "#ffee00"
        )

        ax.plot(
            cx,
            cy,
            "^",
            markersize=5,
            color=marker_color,
            markeredgecolor="black",
            markeredgewidth=0.3,
            zorder=2
        )


    traj_line, = ax.plot(
        [],
        [],
        "-",
        color="#44aaff",
        linewidth=1.5,
        alpha=0.7,
        zorder=3
    )

    
    robot_circle = plt.Circle(
        (robot.x, robot.y),
        SHELL_RADIUS_M,
        color="#00ccff",
        zorder=5,
        alpha=0.9
    )

    ax.add_patch(robot_circle)

    steer_arrow_container = [None]

   
    hud_text = ax.text(
        1,
        TRACK_WIDTH_M * 0.9,
        "",
        color="white",
        fontsize=9,
        va="top",
        zorder=6,
        bbox=dict(
            boxstyle="round,pad=0.3",
            facecolor="#00000080",
            edgecolor="none"
        )
    )

    
    legend_elements = [
        mpatches.Patch(
            color="#ff4444",
            label="Red cone (right wall)"
        ),
        mpatches.Patch(
            color="#ffee00",
            label="Yellow cone (left wall)"
        ),
        mpatches.Patch(
            color="#00ccff",
            label="Robot"
        ),
        mpatches.Patch(
            color="#44aaff",
            label="Trajectory"
        )
    ]

    ax.legend(
        handles=legend_elements,
        loc="upper right",
        facecolor="#1a1a2e",
        edgecolor="#555577",
        labelcolor="white",
        fontsize=7
    )

    ax.set_title(
        "Wrecking Ball - 2D Track Simulation",
        color="white",
        fontsize=12,
        pad=10
    )

    

    def _animate(frame_idx: int):

        nonlocal final_status

        if (
            sim_time[0] >= SIM_DURATION_S
            or robot.x >= TRACK_LENGTH_M
        ):
            return (
                traj_line,
                robot_circle,
                hud_text
            )

        

        if not nav_started[0]:

            navigator.start()
            nav_started[0] = True

        

        perception = make_perception(
            robot.x,
            robot.y,
            robot.heading
        )

      
        imu = driver.read_imu()

        sim_frame = {
            "perception": perception,
            "imu": {
                "pitch_deg": imu.get("pitch", 0.0)
            }
        }

        
        status = navigator.update(sim_frame)

        final_status = status


        actual_speed = driver.current_speed_ms

       

        current_imu = driver.read_imu()

        current_yaw = float(
            current_imu.get("yaw", 0.0)
        )

        if previous_yaw[0] is None:

            yaw_rate = 0.0

        else:

         
            delta_yaw_deg = (
                (current_yaw - previous_yaw[0] + 180.0)
                % 360.0
            ) - 180.0

            
            yaw_rate = math.radians(
                delta_yaw_deg
            ) / DT

        previous_yaw[0] = current_yaw

        

        robot.step(
            actual_speed,
            yaw_rate,
            DT
        )

        sim_time[0] += DT

        
        trajectory["x"].append(robot.x)
        trajectory["y"].append(robot.y)

        traj_line.set_data(
            trajectory["x"],
            trajectory["y"]
        )

       
        robot_circle.set_center(
            (robot.x, robot.y)
        )

        
        if steer_arrow_container[0] is not None:

            steer_arrow_container[0].remove()
            steer_arrow_container[0] = None

        steer_val = status.get(
            "steer_smooth",
            0.0
        )

        arrow_len = steer_val * 0.8

        if abs(arrow_len) > 0.02:

            arr = ax.annotate(
                "",
                xy=(
                    robot.x,
                    robot.y + arrow_len
                ),
                xytext=(
                    robot.x,
                    robot.y
                ),
                arrowprops=dict(
                    arrowstyle="->",
                    color="#ff9900",
                    lw=2
                ),
                zorder=7
            )

            steer_arrow_container[0] = arr



        sector_name = status.get(
            "sector",
            "?"
        )

        elapsed = status.get(
            "elapsed",
            0.0
        )

        hud_str = (
            f"t={elapsed:5.1f}s | "
            f"{sector_name.upper():10s}\n"
            f"x={robot.x:5.1f}m  "
            f"y={robot.y:+.2f}m\n"
            f"speed={actual_speed:.2f} m/s\n"
            f"vy={status['vy']:.2f}  "
            f"steer={steer_val:+.2f}"
        )

        hud_text.set_text(hud_str)

        hud_text.set_x(
            max(1.0, robot.x - 5)
        )

        return (
            traj_line,
            robot_circle,
            hud_text
        )

   

    total_frames = int(
        SIM_DURATION_S / DT
    )

    interval_ms = int(
        1000 / FPS
    )

    anim = FuncAnimation(
        fig,
        _animate,
        frames=total_frames,
        interval=interval_ms,
        blit=False,
        repeat=False
    )

    plt.tight_layout()
    plt.show()

    return anim

if __name__ == "__main__":

    _anim = run()
