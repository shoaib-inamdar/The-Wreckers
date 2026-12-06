"""
lcd_driver.py — LCD 16×2 driver for the Wrecking Ball robot.

Hardware: HD44780-compatible 16×2 LCD connected via I2C PCF8574 backpack.
Default I2C address: 0x27 (some modules use 0x3F — check with i2cdetect -y 1).

On Raspberry Pi:
  uv add RPLCD smbus2

On PC (simulation): LcdDriver falls back to console-print mode automatically.

Usage:
  lcd = LcdDriver()
  lcd.show("RUNNING", 11.4)
  lcd.close()
"""

import logging
import time

log = logging.getLogger(__name__)

LCD_I2C_ADDRESS = 0x27   # or 0x3F — depends on your PCF8574 chip
LCD_I2C_PORT    = 1      # Raspberry Pi I2C bus 1


class LcdDriver:
    """
    HD44780 16×2 LCD driver via I2C PCF8574 backpack.

    Falls back to console print when RPLCD / smbus2 is not available,
    so the same code works on a laptop during development.
    """

    def __init__(self, addr: int = LCD_I2C_ADDRESS, port: int = LCD_I2C_PORT):
        self._real = False
        try:
            from RPLCD.i2c import CharLCD   # type: ignore
            self._lcd = CharLCD(
                i2c_expander="PCF8574",
                address=addr,
                port=port,
                cols=16, rows=2,
                charmap="A02",
                auto_linebreaks=True,
            )
            self._lcd.clear()
            self._real = True
            log.info("[LCD] 16×2 LCD ready at 0x%02X on bus %d", addr, port)
        except Exception as e:
            log.warning("[LCD] RPLCD not available or LCD not found (%s). "
                        "Using console fallback.", e)
            self._lcd = None

    def show(self, mode: str, battery_v: float) -> None:
        """
        Display mode and battery voltage on the LCD.

        Row 0:  WRECKING BALL
        Row 1:  <mode>  <battery>V
        """
        line1 = "WRECKING BALL   "[:16]
        line2 = f"{mode[:8]:<9}{battery_v:.1f}V"[:16]

        if self._real and self._lcd is not None:
            try:
                self._lcd.cursor_pos = (0, 0)
                self._lcd.write_string(line1)
                self._lcd.cursor_pos = (1, 0)
                self._lcd.write_string(line2)
            except Exception as e:
                log.error("[LCD] Write error: %s", e)
        else:
            # Console fallback
            print(f"[LCD] |{line1}|")
            print(f"      |{line2}|")

    def message(self, text: str) -> None:
        """
        Show an arbitrary message (up to 32 chars across 2 rows).
        Useful for startup messages and error codes.
        """
        row1 = text[:16].ljust(16)
        row2 = text[16:32].ljust(16) if len(text) > 16 else " " * 16

        if self._real and self._lcd is not None:
            try:
                self._lcd.cursor_pos = (0, 0)
                self._lcd.write_string(row1)
                self._lcd.cursor_pos = (1, 0)
                self._lcd.write_string(row2)
            except Exception as e:
                log.error("[LCD] Write error: %s", e)
        else:
            print(f"[LCD] |{row1}|")
            print(f"      |{row2}|")

    def clear(self) -> None:
        """Clear the LCD display."""
        if self._real and self._lcd is not None:
            try:
                self._lcd.clear()
            except Exception as e:
                log.error("[LCD] Clear error: %s", e)
        else:
            print("[LCD] <CLEARED>")

    def close(self) -> None:
        """Release the I2C bus."""
        if self._real and self._lcd is not None:
            try:
                self._lcd.clear()
                self._lcd.close(clear=True)
            except Exception:
                pass
        log.info("[LCD] Closed.")

