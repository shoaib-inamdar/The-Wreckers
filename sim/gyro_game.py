"""
gyro_game.py — Tilt-to-control ball game using MPU-6050 via Arduino serial.

Controls:
  - Tilt the board left/right/forward/back to roll the ball.
  - Press R to reset ball to centre.
  - Press Q or close window to quit.

Requirements:
  uv add pygame pyserial

Usage:
  uv run python sim/gyro_game.py --port COM3           # Windows
  uv run python sim/gyro_game.py --port /dev/ttyUSB0  # Linux / Pi

Arduino sketch must output lines like:
  ROLL:-5.23,PITCH:12.44
at 115200 baud.
"""

import argparse
import sys
import threading
import time

import pygame

# ── Serial reader (same as imu_serial_reader.py) ──────────────────────────────

class IMUSerialReader:
    """
    Background thread that reads ROLL/PITCH lines from Arduino serial.
    Thread-safe: call read() from any thread.
    """

    def __init__(self, port: str, baud: int = 115200):
        try:
            import serial  # noqa: F401
            self._serial_ok = True
        except ImportError:
            print("[GYRO_GAME] WARNING: pyserial not installed. Using demo mode.")
            print("            Install with: uv add pyserial")
            self._serial_ok = False

        self._port   = port
        self._baud   = baud
        self._roll   = 0.0
        self._pitch  = 0.0
        self._lock   = threading.Lock()
        self._running = False
        self._thread  = None

    def start(self) -> None:
        self._running = True
        self._thread  = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False

    def read(self) -> dict:
        with self._lock:
            return {"roll": self._roll, "pitch": self._pitch}

    def _run(self) -> None:
        if not self._serial_ok:
            return   # demo mode — values stay at 0

        import serial
        try:
            ser = serial.Serial(self._port, self._baud, timeout=1)
            print(f"[GYRO_GAME] Connected to {self._port} @ {self._baud} baud")
        except Exception as e:
            print(f"[GYRO_GAME] Cannot open serial port {self._port}: {e}")
            print("[GYRO_GAME] Falling back to demo mode (all zeros).")
            return

        while self._running:
            try:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if line.startswith("ROLL:"):
                    parts = line.split(",")
                    roll  = float(parts[0].split(":")[1])
                    pitch = float(parts[1].split(":")[1])
                    with self._lock:
                        self._roll  = roll
                        self._pitch = pitch
            except Exception:
                pass

        ser.close()


# ── Game constants ─────────────────────────────────────────────────────────────

SCREEN_W,  SCREEN_H  = 700, 700
ARENA_X,   ARENA_Y   = 50,  50
ARENA_W,   ARENA_H   = 600, 600
BALL_RADIUS           = 20
BALL_MAX_SPEED        = 8.0    # pixels per frame
TILT_SENSITIVITY      = 0.4    # pixels/frame per degree of tilt
FRICTION              = 0.92   # velocity decay per frame
FPS                   = 60

# Colour palette
BG_COLOR        = (13,  13,  13)
ARENA_COLOR     = (25,  25,  40)
ARENA_BORDER    = (80,  80,  150)
BALL_COLOR      = (100, 180, 255)
BALL_SHADOW     = (60,  100, 180)
WALL_COLOR      = (220, 60,  60)
TEXT_COLOR      = (220, 220, 220)
HEADER_COLOR    = (80,  200, 120)
TILT_COLOR_OK   = (80,  200, 120)
TILT_COLOR_WARN = (255, 160, 20)

OBSTACLES = [
    pygame.Rect(200, 200, 60,  60),
    pygame.Rect(400, 300, 60,  60),
    pygame.Rect(280, 420, 100, 30),
    pygame.Rect(150, 480, 60,  60),
    pygame.Rect(480, 160, 60,  60),
]

GOAL = pygame.Rect(ARENA_X + ARENA_W - 70, ARENA_Y + ARENA_H - 70, 60, 60)


# ── Helper ─────────────────────────────────────────────────────────────────────

def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def draw_rounded_rect(surf, color, rect, radius=10):
    pygame.draw.rect(surf, color, rect, border_radius=radius)


# ── Game class ─────────────────────────────────────────────────────────────────

class GyroGame:

    def __init__(self, port: str):
        pygame.init()
        pygame.display.set_caption("🎮 Wrecking Ball Gyro Game")

        self.screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
        self.clock  = pygame.time.Clock()
        self.font   = pygame.font.SysFont("Segoe UI", 18, bold=False)
        self.font_lg= pygame.font.SysFont("Segoe UI", 28, bold=True)

        # Ball state
        self._reset_ball()

        # Score
        self.goals       = 0
        self.start_time  = time.monotonic()
        self.last_tilt   = {"roll": 0.0, "pitch": 0.0}

        # IMU reader
        self.imu = IMUSerialReader(port)
        self.imu.start()

    def _reset_ball(self):
        self.ball_x  = float(ARENA_X + ARENA_W // 2)
        self.ball_y  = float(ARENA_Y + ARENA_H // 2)
        self.ball_vx = 0.0
        self.ball_vy = 0.0

    def _apply_tilt(self, roll: float, pitch: float):
        """Convert tilt angles → velocity acceleration."""
        ax = roll  *  TILT_SENSITIVITY   # roll right → move right
        ay = pitch * -TILT_SENSITIVITY   # pitch forward (negative) → move up

        self.ball_vx = clamp(
            self.ball_vx * FRICTION + ax,
            -BALL_MAX_SPEED, BALL_MAX_SPEED
        )
        self.ball_vy = clamp(
            self.ball_vy * FRICTION + ay,
            -BALL_MAX_SPEED, BALL_MAX_SPEED
        )

    def _move_ball(self):
        """Move ball and handle wall + obstacle collisions."""
        new_x = self.ball_x + self.ball_vx
        new_y = self.ball_y + self.ball_vy

        # Arena walls
        left   = ARENA_X + BALL_RADIUS
        right  = ARENA_X + ARENA_W - BALL_RADIUS
        top    = ARENA_Y + BALL_RADIUS
        bottom = ARENA_Y + ARENA_H - BALL_RADIUS

        hit_wall = False
        if new_x < left:
            new_x = left;    self.ball_vx = abs(self.ball_vx) * 0.6; hit_wall=True
        if new_x > right:
            new_x = right;   self.ball_vx = -abs(self.ball_vx) * 0.6; hit_wall=True
        if new_y < top:
            new_y = top;     self.ball_vy = abs(self.ball_vy) * 0.6; hit_wall=True
        if new_y > bottom:
            new_y = bottom;  self.ball_vy = -abs(self.ball_vy) * 0.6; hit_wall=True

        # Obstacle collisions (simple AABB)
        ball_rect = pygame.Rect(
            new_x - BALL_RADIUS, new_y - BALL_RADIUS,
            BALL_RADIUS * 2, BALL_RADIUS * 2
        )
        for obs in OBSTACLES:
            if ball_rect.colliderect(obs):
                hit_wall = True
                # Push ball out of obstacle
                overlap_x = min(ball_rect.right - obs.left, obs.right - ball_rect.left)
                overlap_y = min(ball_rect.bottom - obs.top,  obs.bottom - ball_rect.top)
                if overlap_x < overlap_y:
                    if self.ball_vx > 0:
                        new_x = obs.left - BALL_RADIUS
                    else:
                        new_x = obs.right + BALL_RADIUS
                    self.ball_vx *= -0.6
                else:
                    if self.ball_vy > 0:
                        new_y = obs.top - BALL_RADIUS
                    else:
                        new_y = obs.bottom + BALL_RADIUS
                    self.ball_vy *= -0.6

        self.ball_x = new_x
        self.ball_y = new_y
        return hit_wall

    def _check_goal(self):
        ball_rect = pygame.Rect(
            self.ball_x - BALL_RADIUS, self.ball_y - BALL_RADIUS,
            BALL_RADIUS * 2, BALL_RADIUS * 2
        )
        if ball_rect.colliderect(GOAL):
            self.goals += 1
            self._reset_ball()

    def _draw(self, roll: float, pitch: float):
        self.screen.fill(BG_COLOR)

        # ── Arena ──
        draw_rounded_rect(self.screen, ARENA_COLOR,
                          pygame.Rect(ARENA_X, ARENA_Y, ARENA_W, ARENA_H), radius=12)
        pygame.draw.rect(self.screen, ARENA_BORDER,
                         pygame.Rect(ARENA_X, ARENA_Y, ARENA_W, ARENA_H),
                         width=3, border_radius=12)

        # ── Goal ──
        pygame.draw.rect(self.screen, (60, 220, 80), GOAL, border_radius=8)
        label = self.font.render("GOAL", True, (10, 10, 10))
        self.screen.blit(label, (GOAL.x + 8, GOAL.y + 20))

        # ── Obstacles ──
        for obs in OBSTACLES:
            pygame.draw.rect(self.screen, WALL_COLOR, obs, border_radius=6)

        # ── Ball shadow ──
        pygame.draw.circle(self.screen, BALL_SHADOW,
                           (int(self.ball_x) + 4, int(self.ball_y) + 6),
                           BALL_RADIUS)

        # ── Ball ──
        pygame.draw.circle(self.screen, BALL_COLOR,
                           (int(self.ball_x), int(self.ball_y)),
                           BALL_RADIUS)

        # ── HUD — tilt bars ──
        hud_x = 20
        hud_y = ARENA_Y + ARENA_H + 15

        def tilt_bar(label: str, value: float, x: int, y: int):
            bar_w, bar_h = 250, 18
            fill = int(clamp((value / 45.0 + 1) / 2.0, 0, 1) * bar_w)
            color = TILT_COLOR_OK if abs(value) < 20 else TILT_COLOR_WARN
            pygame.draw.rect(self.screen, (40, 40, 50),  pygame.Rect(x, y, bar_w, bar_h), border_radius=4)
            pygame.draw.rect(self.screen, color,          pygame.Rect(x, y, fill, bar_h),  border_radius=4)
            pygame.draw.rect(self.screen, (100, 100, 110), pygame.Rect(x, y, bar_w, bar_h), 1, border_radius=4)
            lbl = self.font.render(f"{label}: {value:+.1f}°", True, TEXT_COLOR)
            self.screen.blit(lbl, (x + bar_w + 8, y))

        tilt_bar("Roll  (L/R)",    roll,  hud_x,       hud_y)
        tilt_bar("Pitch (F/B)",    pitch, hud_x + 310, hud_y)

        # ── Score & Timer ──
        elapsed = int(time.monotonic() - self.start_time)
        score_text = self.font_lg.render(
            f"Goals: {self.goals}   Time: {elapsed}s", True, HEADER_COLOR
        )
        self.screen.blit(score_text, (hud_x, hud_y + 35))

        hint = self.font.render("R = reset ball    Q = quit", True, (120, 120, 140))
        self.screen.blit(hint, (hud_x, hud_y + 70))

        pygame.display.flip()

    def run(self):
        print("[GYRO_GAME] Starting. Tilt the board to roll the ball into the goal!")
        print("            If no Arduino connected, ball stays at centre (tilt = 0).")
        print("            Press R to reset, Q to quit.\n")

        running = True
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_q:
                        running = False
                    elif event.key == pygame.K_r:
                        self._reset_ball()

            imu_data = self.imu.read()
            roll  = imu_data["roll"]
            pitch = imu_data["pitch"]

            self._apply_tilt(roll, pitch)
            self._move_ball()
            self._check_goal()
            self._draw(roll, pitch)

            self.clock.tick(FPS)

        self.imu.stop()
        pygame.quit()
        print(f"[GYRO_GAME] Final score: {self.goals} goals in "
              f"{int(time.monotonic() - self.start_time)} seconds")


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="Gyro tilt ball game")
    parser.add_argument(
        "--port", default="COM3",
        help="Serial port of Arduino (e.g. COM3 on Windows, /dev/ttyUSB0 on Linux). "
             "If the port cannot be opened, the game runs in demo mode (ball stays still)."
    )
    args = parser.parse_args()

    game = GyroGame(args.port)
    game.run()


if __name__ == "__main__":
    main()

