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
import os
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sim.imu_serial_reader import IMUSerialReader


def make_box_vertices() -> np.ndarray:
    """8 vertices of a unit box centred at origin (representing the robot body)."""
    dx, dy, dz = 1.5, 0.5, 2.0
    return np.array([
        [-dx, -dy, -dz], [+dx, -dy, -dz], [+dx, +dy, -dz], [-dx, +dy, -dz],
        [-dx, -dy, +dz], [+dx, -dy, +dz], [+dx, +dy, +dz], [-dx, +dy, +dz],
    ])
    return corners


def rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """ZYX Euler rotation matrix."""
    r, p, y = np.radians(roll_deg), np.radians(pitch_deg), np.radians(yaw_deg)
    Rx = np.array([[1,0,0],[0,np.cos(r),-np.sin(r)],[0,np.sin(r),np.cos(r)]])
    Ry = np.array([[np.cos(p),0,np.sin(p)],[0,1,0],[-np.sin(p),0,np.cos(p)]])
    Rz = np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]])
    return Rz @ Ry @ Rx


def box_faces(v: np.ndarray) -> list:
    """Return 6 faces of the box as polygon vertex lists."""
    return [
        [v[0],v[1],v[2],v[3]], [v[4],v[5],v[6],v[7]],
        [v[0],v[1],v[5],v[4]], [v[2],v[3],v[7],v[6]],
        [v[0],v[3],v[7],v[4]], [v[1],v[2],v[6],v[5]],
    ]


def main(port: str) -> None:
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    reader = IMUSerialReader(port=port)
    reader.start()

    fig = plt.figure(figsize=(9, 7))
    ax  = fig.add_subplot(111, projection="3d")
    ax.set_xlim([-3,3]); ax.set_ylim([-3,3]); ax.set_zlim([-3,3])
    ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    ax.set_title("MPU-6050 Real-time Tilt Visualizer\nTilt the sensor to see it move!")

    base_verts  = make_box_vertices()
    face_colors = ["#4a90d9","#7ec8e3","#2c5f8a","#1a3a5c","#5ba3c9","#9ed8f0"]
    poly        = Poly3DCollection(box_faces(base_verts), alpha=0.8)
    poly.set_facecolor(face_colors)
    poly.set_edgecolor("black")
    ax.add_collection3d(poly)

    hud = ax.text2D(0.02, 0.95, "", transform=ax.transAxes, fontsize=11, color="white",
                    bbox=dict(boxstyle="round", facecolor="#1a1a2e", alpha=0.8))

    def update(_):
        d = reader.latest
        R = rotation_matrix(d["roll"], d["pitch"], d["yaw"])
        poly.set_verts(box_faces((R @ base_verts.T).T))
        hud.set_text(f"Roll:  {d['roll']:+7.2f}°\nPitch: {d['pitch']:+7.2f}°\nYaw:   {d['yaw']:+8.2f}°")
        return poly, hud

    ani = animation.FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    plt.tight_layout()
    try:
        plt.show()
    finally:
        reader.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="IMU 3D Tilt Visualizer")
    parser.add_argument("--port", default="COM3",help="Arduino serial port")
    args = parser.parse_args()
    main(args.port)
