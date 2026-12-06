import asyncio
import base64
import json
import time
import logging

import cv2
from fastapi import WebSocket, WebSocketDisconnect
from config.settings import WATCHDOG_MS

log = logging.getLogger(__name__)


class ControlWebSocketHandler:
    """
    Manages a single phone ↔ robot control WebSocket connection.
    One instance is created per connection and thrown away on disconnect.

    Message format (phone → robot):  {"vy": 0.5, "steer": -0.2}
    Reply format   (robot → phone):  {"ok": true}  or  {"ok": false, "reason": "..."}
    """

    def __init__(self, websocket: WebSocket, controller, safety):
        self.websocket = websocket
        self.controller = controller
        self.safety = safety
        self.last_msg_time = time.monotonic()
        self._watchdog_task: asyncio.Task | None = None

    async def run(self) -> None:
        """Accept the connection then loop: receive → drive → reply."""
        await self.websocket.accept()
        self._watchdog_task = asyncio.create_task(self._watchdog_loop())

        try:
            while True:
                # Wait for the next message (raises WebSocketDisconnect on close)
                raw = await self.websocket.receive_text()
                self.last_msg_time = time.monotonic()

                try:
                    data = json.loads(raw)

                    # ── Remote kill switch ───────────────────────────────────
                    if data.get("type") == "kill":
                        log.critical("[WS-CTRL] 🔴 Remote kill switch received via WebSocket!")
                        self.safety.emergency_stop()
                        await self.websocket.send_text(json.dumps({"killed": True}))
                        continue

                    vy    = float(data.get("vy",    0.0))
                    steer = float(data.get("steer", 0.0))
                except (json.JSONDecodeError, ValueError, TypeError) as exc:
                    await self.websocket.send_text(
                        json.dumps({"ok": False, "reason": f"Bad message: {exc}"})
                    )
                    continue

                ok = self.controller.drive(vy, steer)
                await self.websocket.send_text(json.dumps({"ok": ok}))

        except WebSocketDisconnect:
            log.info("[WS-CTRL] Phone disconnected — emergency stop.")
        except Exception as exc:
            log.error("[WS-CTRL] Unexpected error: %s", exc)
        finally:
            if self._watchdog_task and not self._watchdog_task.done():
                self._watchdog_task.cancel()
            self.safety.emergency_stop()

    async def _watchdog_loop(self) -> None:
        """
        Background task: fires every 50 ms and checks whether a command has
        arrived within WATCHDOG_MS milliseconds. If not, kills motors.
        """
        try:
            while True:
                await asyncio.sleep(0.05)  # check every 50 ms
                elapsed_ms = (time.monotonic() - self.last_msg_time) * 1000
                if elapsed_ms > WATCHDOG_MS:
                    log.warning("[WS-CTRL] Watchdog fired (%.0f ms) — stopping.", elapsed_ms)
                    self.safety.emergency_stop()
                    # Reset the timer so we don't spam emergency_stop every 50 ms
                    self.last_msg_time = time.monotonic()
        except asyncio.CancelledError:
            pass  # normal shutdown


class CameraWebSocketHandler:
    """
    Streams camera frames to the phone as base64-encoded JPEG images.

    Message format (robot → phone): {"frame": "<base64 JPEG string>"}
    ~10 fps, quality 70 — easy on a Wi-Fi network.
    """

    def __init__(self, websocket: WebSocket, hal):
        self.websocket = websocket
        self.hal = hal

    async def run(self) -> None:
        """Accept connection then push frames at ~10 fps."""
        await self.websocket.accept()

        try:
            while True:
                frame = self.hal.get_camera_frame()   # numpy (480, 640, 3) uint8

                # Encode frame to JPEG bytes
                ok, buf = cv2.imencode(
                    ".jpg", frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 70]
                )
                if not ok:
                    await asyncio.sleep(0.1)
                    continue

                b64 = base64.b64encode(buf.tobytes()).decode("ascii")
                await self.websocket.send_text(json.dumps({"frame": b64}))

                await asyncio.sleep(0.1)   # ~10 fps

        except WebSocketDisconnect:
            log.info("[WS-CAM] Phone disconnected from camera stream.")
        except Exception as exc:
            log.error("[WS-CAM] Error: %s", exc)
