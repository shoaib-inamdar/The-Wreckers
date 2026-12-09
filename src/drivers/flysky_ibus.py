
# src/drivers/flysky_ibus.py
"""
FlySky FS-i6X iBUS receiver driver for Raspberry Pi.

Reads 20-byte iBUS packets from /dev/ttyS0 at 115200 baud.
Packet format:
  Byte 0:    0x20  (length = 32, but packet is 20 bytes in some versions)
  Byte 1:    0x40  (command)
  Bytes 2-21: 10 channels × 2 bytes little-endian (1000–2000 µs each)
  Bytes 20-21: checksum (0xFFFF - sum of bytes 0-19)

Channel mapping (FS-i6X default):
  CH1: Right stick X  (aileron)   → ballast steer
  CH2: Right stick Y  (elevator)  → not used (ground robot)
  CH3: Left  stick Y  (throttle)  → drive power
  CH4: Left  stick X  (rudder)    → not used
  CH5: SWA 3-pos switch           → mode (1000=MANUAL / 1500=AUTO / 2000=JARVIS)
  CH6: SWB 2-pos switch           → kill arm/disarm
  CH9: VRA (left knob)            → speed limit
  CH10: VRB (right knob)          → steer sensitivity

Install: uv add pyserial
"""

import threading
import time
import logging
from typing import Optional

try:
    import serial
    _SERIAL_AVAILABLE = True
except ImportError:
    _SERIAL_AVAILABLE = False
    print("[FlySky] pyserial not installed. Run: uv add pyserial")

log = logging.getLogger(__name__)

IBUS_HEADER = (0x20, 0x40)
IBUS_PACKET_LEN = 32
NUM_CHANNELS = 10
CH_MID = 1500
CH_MIN = 1000
CH_MAX = 2000


class FlySkyIBUS:
    """Thread-safe FlySky FS-i6X iBUS receiver driver."""

    def __init__(self, port: str = "/dev/ttyS0", baud: int = 115200):
        self._port = port
        self._baud = baud
        self._channels = [CH_MID] * NUM_CHANNELS
        self._lock = threading.Lock()
        self._running = False
        from typing import Optional
        self._thread: Optional[threading.Thread] = None
        self._ser = None
        self._packet_count = 0
        self._error_count = 0

    # ── Lifecycle ────────────────────────────────────────────────────────────
    def start(self) -> None:
        if not _SERIAL_AVAILABLE:
            log.error("[FlySky] pyserial not installed — cannot start")
            return

        self._ser = serial.Serial(
            self._port,
            self._baud,
            timeout=0.1
        )

        self._running = True
        self._thread = threading.Thread(
            target=self._run,
            daemon=True,
            name="flysky-ibus"
        )
        self._thread.start()

        log.info(
            "[FlySky] Started on %s at %d baud",
            self._port,
            self._baud
        )

    def stop(self) -> None:
        self._running = False

        if self._thread:
            self._thread.join(timeout=2.0)

        if self._ser:
            self._ser.close()

        log.info(
            "[FlySky] Stopped. Packets: %d, Errors: %d",
            self._packet_count,
            self._error_count
        )

    # ── Background reader ────────────────────────────────────────────────────
    def _run(self) -> None:
        buf = bytearray()

        while self._running:
            try:
                chunk = self._ser.read(32)

                if chunk:
                    buf.extend(chunk)

                    # Find valid packet header in buffer
                    while len(buf) >= IBUS_PACKET_LEN:

                        # Find header 0x20 0x40
                        idx = -1

                        for i in range(len(buf) - 1):
                            if buf[i] == 0x20 and buf[i + 1] == 0x40:
                                idx = i
                                break

                        if idx < 0:
                            buf.clear()
                            break

                        if idx > 0:
                            del buf[:idx]

                        if len(buf) < IBUS_PACKET_LEN:
                            break

                        pkt = buf[:IBUS_PACKET_LEN]
                        del buf[:IBUS_PACKET_LEN]

                        if self._validate(pkt):
                            self._parse(pkt)
                            self._packet_count += 1
                        else:
                            self._error_count += 1

            except Exception as e:
                log.error("[FlySky] Serial error: %s", e)
                time.sleep(0.05)

    def _validate(self, pkt: bytearray) -> bool:
        """Verify iBUS checksum: 0xFFFF - sum(bytes[0:28])."""

        checksum = 0xFFFF - sum(pkt[:28])
        received = pkt[28] | (pkt[29] << 8)

        return (checksum & 0xFFFF) == received

    def _parse(self, pkt: bytearray) -> None:
        """Extract 10 channel values from packet bytes 2–21."""

        channels = []

        for i in range(NUM_CHANNELS):
            lo = pkt[2 + i * 2]
            hi = pkt[3 + i * 2]

            val = lo | (hi << 8)
            val = max(CH_MIN, min(CH_MAX, val))

            channels.append(val)

        with self._lock:
            self._channels = channels

    # ── Public API ───────────────────────────────────────────────────────────
    def get_channels(self) -> dict:
        """Return all 10 channels as dict (CH1–CH10, values 1000–2000)."""

        with self._lock:
            ch = self._channels[:]

        return {
            f"ch{i + 1}": ch[i]
            for i in range(NUM_CHANNELS)
        }

    @staticmethod
    def normalize(raw: int) -> float:
        """Map 1000–2000 → -1.0 to +1.0."""

        return (raw - CH_MID) / (CH_MAX - CH_MID)

    def get_drive_command(self) -> tuple[float, float]:
        """
        Return (power, steer) both in -1.0 to +1.0.

        power: CH3 (left stick Y / throttle)
        steer: CH1 (right stick X / aileron)
        """

        ch = self.get_channels()

        power = self.normalize(ch["ch3"])
        steer = self.normalize(ch["ch1"])

        # Apply small dead-band to sticks
        if abs(power) < 0.05:
            power = 0.0

        if abs(steer) < 0.05:
            steer = 0.0

        return power, steer

    def get_mode(self) -> str:
        """
        CH5 (SWA, 3-position):
          1000 = MANUAL
          1500 = AUTO
          2000 = JARVIS
        """

        ch = self.get_channels()
        val = ch["ch5"]

        if val < 1200:
            return "MANUAL"
        elif val < 1700:
            return "AUTO"
        else:
            return "JARVIS"

    def is_kill_armed(self) -> bool:
        """CH6 (SWB) > 1700 → kill switch armed."""

        ch = self.get_channels()
        return ch["ch6"] > 1700

    def get_speed_limit(self) -> float:
        """CH9 (VRA knob) → speed limit 0.3 to 1.0."""

        ch = self.get_channels()

        return 0.3 + self.normalize(ch["ch9"]) * 0.35 + 0.35

    @property
    def is_connected(self) -> bool:
        """True if we have received at least one valid packet recently."""

        return self._packet_count > 0


# ── Standalone test ──────────────────────────────────────────────────────────
if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(
        description="FlySky iBUS live channel display"
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyS0",
        help="Serial port"
    )

    args = parser.parse_args()

    fs = FlySkyIBUS(port=args.port)
    fs.start()

    time.sleep(0.5)

    print(
        "FlySky iBUS live — move sticks to see values. Ctrl+C to stop.\n"
    )

    try:
        while True:
            ch = fs.get_channels()
            power, steer = fs.get_drive_command()
            mode = fs.get_mode()

            kill = "🔴 ARMED" if fs.is_kill_armed() else "🟢 safe"

            print(
                f"\r  CH1={ch['ch1']:4d}  CH2={ch['ch2']:4d}  "
                f"CH3={ch['ch3']:4d}  CH4={ch['ch4']:4d}  "
                f"CH5={ch['ch5']:4d}  CH6={ch['ch6']:4d}  "
                f"| Power={power:+.2f}  Steer={steer:+.2f}  "
                f"Mode={mode:6s}  Kill={kill}",
                end=""
            )

            time.sleep(0.1)

    except KeyboardInterrupt:
        pass

    finally:
        fs.stop()
        print()
