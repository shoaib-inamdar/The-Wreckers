"""
sim/imu_serial_reader.py — Threaded reader for Arduino MPU-6050 serial output.
Parses: ROLL:12.34,PITCH:-5.67,YAW:0.00 at 115200 baud.

Usage:
    from sim.imu_serial_reader import IMUSerialReader
    reader = IMUSerialReader(port="COM3")
    reader.start()
    data = reader.latest  # {"roll": float, "pitch": float, "yaw": float}
    reader.stop()

Run standalone:
    uv run python sim/imu_serial_reader.py --port COM3
"""

import threading
import time

try:
    import serial
    _SERIAL_OK = True
except ImportError:
    _SERIAL_OK = False
    print("[IMU] pyserial not installed. Run: uv add pyserial")


class IMUSerialReader:
    """Threaded reader for Arduino MPU-6050 serial output."""

    def __init__(self, port: str = "COM3", baud: int = 115200):
        self._port    = port
        self._baud    = baud
        self._running = False
        self._ser     = None
        self._thread  = None
        self.latest   = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}

    def start(self) -> None:
        if not _SERIAL_OK:
            print("[IMU] Cannot start — pyserial missing")
            return
        self._ser     = serial.Serial(self._port, self._baud, timeout=1.0)
        time.sleep(2.0)   # wait for Arduino DTR reset
        self._running = True
        self._thread  = threading.Thread(target=self._run, daemon=True)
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


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM3")
    args = parser.parse_args()

    reader = IMUSerialReader(port=args.port)
    reader.start()
    print("Reading IMU — Ctrl+C to stop")
    try:
        while True:
            d = reader.latest
            print(f"\r  Roll: {d['roll']:+7.2f}°   Pitch: {d['pitch']:+7.2f}°   Yaw: {d['yaw']:+8.2f}°", end="")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()

