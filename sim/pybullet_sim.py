"""
PyBullet physics simulation for Wrecking Ball.

Runs the full Planner → Controller → Kinematics pipeline
and applies the resulting forces to a sphere in the physics engine.

Usage:
    uv run python sim/pybullet_sim.py

The GUI window opens. The sphere will drive forward automatically
(cone perception is stubbed — always "gap in front").
"""

import time
import math
from pathlib import Path

import pybullet as p              # BUG FIX: was "pybuilet" (typo)
import pybullet_data              # BUG FIX: was "pybuilet_data" (typo)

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
from src.modes.mode_enum import Mode

# ── Sim constants ──────────────────────────────────────────────────────────────
SPHERE_RADIUS = 0.350     # metres — must match sphere.urdf
SIM_STEP      = 1 / 240   # seconds (PyBullet default timestep)
FORCE_SCALE   = 80.0      # Newtons per unit of normalised wheel speed


def build_fake_perception(steer_error: float = 0.0, gap_width: float = 200.0) -> PerceptionResult:
    """Return a PerceptionResult as if the camera saw a perfect gap ahead."""
    half = gap_width / 2
    left_cone  = ConeDetection(side="left",  x=int(320 - half), y=240, radius=20, color="yellow")
    right_cone = ConeDetection(side="right", x=int(320 + half), y=240, radius=20, color="red")
    # BUG FIX: was "y=24-" (syntax error / typo)
    return PerceptionResult(cones=[left_cone, right_cone], image_width=640)


def run_sim(duration_seconds: float = 0.0) -> None:
    """
    Main simulation loop.
    Args:
        duration_seconds: how long to run before auto-closing (0 = run until window closed)
    """
    # ── Connect to PyBullet ───────────────────────────────────────────────────
    client = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(SIM_STEP)

    p.resetDebugVisualizerCamera(      # BUG FIX: was "resetDebugVisulaizerCamera" (typo)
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
        basePosition=[0, 0, SPHERE_RADIUS + 0.01],
        baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),  # BUG FIX: was "getQuaternionFromFuler" (typo)
    )

    # ── Build the software stack ──────────────────────────────────────────────
    hal        = SimDriver()
    safety     = SafetyLayer(hal)
    mode_fsm   = ModeStateMachine(safety)
    controller = Controller(hal, safety)   # BUG FIX: was "Controller=Controller(...)" which shadowed the class name
    planner    = Planner()
    kinematics = Kinematics()

    # Switch to NORMAL mode so safety layer allows commands
    mode_fsm.request_mode(Mode.NORMAL)

    # ── Precompute wheel force directions ─────────────────────────────────────
    # Each omni-wheel pushes the sphere tangentially (perpendicular to its spoke).
    # Tangent direction of wheel at angle θ: (-sin θ, cos θ)  [same as kinematics row]
    # BUG FIX: was (+sin, +cos) which is the SPOKE direction, not the tangent
    wheel_keys = ["B", "L", "R"]
    wheel_dirs = []
    for key in wheel_keys:
        theta = WHEEL_ANGLES_RAD[key]
        fx = -math.sin(theta)
        fy =  math.cos(theta)
        wheel_dirs.append((fx, fy))

    # ── Simulation loop ───────────────────────────────────────────────────────
    start_time = time.time()
    step       = 0

    print("[SIM] Running. Close the PyBullet window to stop.")

    try:
        while True:
            if duration_seconds > 0 and (time.time() - start_time) > duration_seconds:
                break
            if not p.isConnected(client):
                break

            # Every 10 physics steps (~24 Hz) run the AI pipeline
            if step % 10 == 0:
                perception    = build_fake_perception(steer_error=0.0)
                vy, steer     = planner.plan(perception)

                omega_z       = -steer * 1.0
                w_B, w_L, w_R = kinematics.compute(0.0, vy * MAX_SPEED_MS, omega_z)
                n_B, n_L, n_R = kinematics.normalise(w_B, w_L, w_R)
                speeds        = [n_B, n_L, n_R]

                pos, _ = p.getBasePositionAndOrientation(sphere_id)
                for i, (fx, fy) in enumerate(wheel_dirs):
                    force_mag = speeds[i] * FORCE_SCALE
                    p.applyExternalForce(
                        sphere_id, -1,
                        forceObj=[fx * force_mag, fy * force_mag, 0],
                        posObj=list(pos),
                        flags=p.WORLD_FRAME,
                    )

            p.stepSimulation()
            step += 1

            # Print position every 240 steps (~1 second)
            if step % 240 == 0:
                pos, orn = p.getBasePositionAndOrientation(sphere_id)
                roll, pitch, yaw = p.getEulerFromQuaternion(orn)
                print(f"[SIM] t={step * SIM_STEP:.1f}s  "
                      f"pos=({pos[0]:.2f}, {pos[1]:.2f})  "
                      f"roll={math.degrees(roll):.1f}°  pitch={math.degrees(pitch):.1f}°")

            time.sleep(SIM_STEP)   # real-time pacing

    finally:
        p.disconnect()
        print("[SIM] Disconnected.")


if __name__ == "__main__":
    run_sim(duration_seconds=0)
