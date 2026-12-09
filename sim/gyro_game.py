
# sim/gyro_game.py
"""
Gyro Game — control a ball by tilting the MPU-6050!

Tilt right  → ball moves right
Tilt forward (pitch forward) → ball moves up
Collect yellow stars, avoid red walls.

Run:
    uv run python sim/gyro_game.py --port COM3
    uv run python sim/gyro_game.py --port /dev/ttyUSB0

Controls:
    R   = reset ball to center
    ESC = quit
"""

import argparse
import math
import random
import sys
import time

import pygame

sys.path.insert(0, ".")
from sim.imu_serial_reader import IMUSerialReader


# ── Constants ────────────────────────────────────────────────────────────────

WIDTH, HEIGHT = 800, 600
FPS = 50
BALL_RADIUS = 18
SENSITIVITY = 4.0    # degrees of tilt → pixels/frame of acceleration
FRICTION = 0.92      # velocity decay per frame
NUM_STARS = 8
NUM_WALLS = 6


# ── Colors ──────────────────────────────────────────────────────────────────

BG_COLOR = (15, 15, 40)
BALL_COLOR = (80, 160, 255)
WALL_COLOR = (220, 60, 60)
STAR_COLOR = (255, 215, 0)
TEXT_COLOR = (220, 220, 220)
HUD_BG = (30, 30, 60)


class Star:

    def __init__(self, width: int, height: int):
        self.r = 12
        self.respawn(width, height)

    def respawn(self, width: int, height: int) -> None:
        margin = 60
        self.x = random.randint(margin, width - margin)
        self.y = random.randint(margin, height - margin)
        self.collected = False

    def draw(self, surface: pygame.Surface) -> None:
        if not self.collected:
            pygame.draw.circle(
                surface,
                STAR_COLOR,
                (int(self.x), int(self.y)),
                self.r
            )

            pygame.draw.circle(
                surface,
                (255, 255, 255),
                (int(self.x), int(self.y)),
                self.r,
                2
            )


class Wall:

    def __init__(self, width: int, height: int):
        self.respawn(width, height)

    def respawn(self, width: int, height: int) -> None:
        margin = 100
        self.x = random.randint(margin, width - margin - 100)
        self.y = random.randint(margin, height - margin - 20)
        self.w = random.randint(60, 160)
        self.h = random.randint(15, 30)
        self.rect = pygame.Rect(self.x, self.y, self.w, self.h)

    def draw(self, surface: pygame.Surface) -> None:
        pygame.draw.rect(
            surface,
            WALL_COLOR,
            self.rect,
            border_radius=4
        )


def main(port: str) -> None:

    reader = IMUSerialReader(port=port)
    reader.start()

    pygame.init()

    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("🏐 Wrecking Ball Gyro Game")

    clock = pygame.time.Clock()

    font_l = pygame.font.SysFont("monospace", 20, bold=True)
    font_s = pygame.font.SysFont("monospace", 15)

    # Ball state
    bx, by = float(WIDTH // 2), float(HEIGHT // 2)
    vx, vy = 0.0, 0.0

    # Game objects
    stars = [Star(WIDTH, HEIGHT) for _ in range(NUM_STARS)]
    walls = [Wall(WIDTH, HEIGHT) for _ in range(NUM_WALLS)]

    score = 0
    high_score = 0

    running = True

    while running:

        clock.tick(FPS)

        # ── Events ──────────────────────────────────────────────────────────

        for event in pygame.event.get():

            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:

                if event.key == pygame.K_ESCAPE:
                    running = False

                elif event.key == pygame.K_r:
                    bx, by = float(WIDTH // 2), float(HEIGHT // 2)
                    vx, vy = 0.0, 0.0

        # ── IMU Input ────────────────────────────────────────────────────────

        imu = reader.latest

        roll = imu["roll"]      # positive = tilt right → move right
        pitch = imu["pitch"]    # positive = tilt forward → move up

        # Deadband ±2°
        ax_input = roll if abs(roll) > 2.0 else 0.0
        ay_input = -pitch if abs(pitch) > 2.0 else 0.0

        # Invert: pitch forward = up on screen
        vx += ax_input * SENSITIVITY * 0.1
        vy += ay_input * SENSITIVITY * 0.1

        vx *= FRICTION
        vy *= FRICTION

        bx += vx
        by += vy

        # ── Wall collisions ──────────────────────────────────────────────────

        for wall in walls:

            ball_rect = pygame.Rect(
                bx - BALL_RADIUS,
                by - BALL_RADIUS,
                BALL_RADIUS * 2,
                BALL_RADIUS * 2
            )

            if ball_rect.colliderect(wall.rect):
                vx *= -0.5
                vy *= -0.5
                bx += vx * 2
                by += vy * 2

        # ── Boundary bounce ──────────────────────────────────────────────────

        if bx < BALL_RADIUS:
            bx = BALL_RADIUS
            vx = abs(vx) * 0.6

        if bx > WIDTH - BALL_RADIUS:
            bx = WIDTH - BALL_RADIUS
            vx = -abs(vx) * 0.6

        if by < BALL_RADIUS:
            by = BALL_RADIUS
            vy = abs(vy) * 0.6

        if by > HEIGHT - BALL_RADIUS:
            by = HEIGHT - BALL_RADIUS
            vy = -abs(vy) * 0.6

        # ── Star collection ──────────────────────────────────────────────────

        for star in stars:

            if not star.collected:

                dist = math.hypot(
                    bx - star.x,
                    by - star.y
                )

                if dist < BALL_RADIUS + star.r:
                    star.collected = True
                    score += 10
                    high_score = max(high_score, score)

        # Respawn collected stars
        if all(s.collected for s in stars):
            stars = [
                Star(WIDTH, HEIGHT)
                for _ in range(NUM_STARS)
            ]

        # ── Draw ─────────────────────────────────────────────────────────────

        screen.fill(BG_COLOR)

        for wall in walls:
            wall.draw(screen)

        for star in stars:
            star.draw(screen)

        # Ball with glow effect
        for r_offset in [6, 3, 0]:

            alpha_surf = pygame.Surface(
                (BALL_RADIUS * 2 + r_offset * 2,) * 2,
                pygame.SRCALPHA
            )

            glow_col = (*BALL_COLOR, 50 if r_offset > 0 else 255)

            pygame.draw.circle(
                alpha_surf,
                glow_col,
                (BALL_RADIUS + r_offset,) * 2,
                BALL_RADIUS + r_offset
            )

            screen.blit(
                alpha_surf,
                (
                    int(bx) - BALL_RADIUS - r_offset,
                    int(by) - BALL_RADIUS - r_offset
                )
            )

        # ── HUD ──────────────────────────────────────────────────────────────

        hud_lines = [
            f"Roll:  {roll:+7.1f}°",
            f"Pitch: {pitch:+7.1f}°",
            f"Score: {score}  Best: {high_score}",
            "R=reset  ESC=quit",
        ]

        pygame.draw.rect(
            screen,
            HUD_BG,
            (8, 8, 200, 90),
            border_radius=8
        )

        for i, line in enumerate(hud_lines):

            col = (
                TEXT_COLOR if i < 2
                else (180, 220, 180) if i == 2
                else (150, 150, 150)
            )

            txt = font_s.render(line, True, col)
            screen.blit(txt, (16, 14 + i * 20))

        pygame.display.flip()

    pygame.quit()
    reader.stop()


if __name__ == "__main__":

    parser = argparse.ArgumentParser(
        description="Gyro Tilt Game"
    )

    parser.add_argument(
        "--port",
        default="COM3",
        help="Arduino serial port"
    )

    args = parser.parse_args()
    main(args.port)
