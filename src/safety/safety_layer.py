import time
from src.hal.interface import HardwareInterface

MAX_SPEED=1.0
JARVIS_MAX_SPEED=0.6
MAX_TILT_DEG=45.0
WATCHDOG_MS=300

class SafetyLayer:
    """
    The only code allowed to call set_motor_speeds() on the HAL.
    Every motor command from every mode must pass through here.
    """
    def __init__(self,hal:HardwareInterface):
        self.hal=hal
        self.last_command_time=time.monotonic()

        self.emergency_stopped=False
        print("[SAFETY] SafetyLayer ready.")

    def send_speeds(self,wheel_b:float,wheel_l:float,wheel_r:float,jarvis_mode:bool=False)->bool:
        """Validate and forward motor speeds to the HAL.
        Returns True if the command was sent, False if it was blocked."""

        if self.emergency_stopped is True:
            print("Warning")
            return False
        
        if not self._check_watchdog():
            return False

        limit = JARVIS_MAX_SPEED if jarvis_mode else MAX_SPEED

        wheel_b = max(-limit, min(+limit, wheel_b))
        wheel_l = max(-limit, min(+limit, wheel_l))
        wheel_r = max(-limit, min(+limit, wheel_r))

        if not self._check_tilt():
            return False
        
        self.last_command_time=time.monotonic()

        self.hal.set_motor_speeds(wheel_b,wheel_l,wheel_r)
        return True

    def emergency_stop(self)->None:
        """Immediately stop all motors and latch the fault.
        The robot will not move again until reset() is called."""

        self.hal.set_motor_speeds(0.0,0.0,0.0)
        self.emergency_stopped=True
        print("[SAFETY] ⚠️  EMERGENCY STOP — motors zeroed, fault latched.")

    
    def reset(self)->None:
        """Clear the latched emergency stop so normal operation can resume.
        Only call this after the fault has been investigated."""

        self.emergency_stopped=False
        self.last_command_time=time.monotonic()
        print("[SAFETY] Fault cleared — ready to resume.")

    def tick(self)->None:
        """Call this regularly (e.g. every 50 ms) to let the watchdog fire
        if no commands have arrived."""
        self._check_watchdog()

    def _check_watchdog(self)->bool:
        """Returns True if commands are arriving on time.
        Returns False (and stops motors) if too much time has passed."""

        elapsed_ms=(time.monotonic()-self.last_command_time)*1000
        if elapsed_ms > WATCHDOG_MS:
            self.hal.set_motor_speeds(0.0, 0.0, 0.0)
            print(f"[SAFETY] Watchdog fired after {elapsed_ms:.0f} ms — motors stopped.")
            return False
        
        return True

    def _check_tilt(self)-> bool:
        """ Returns True if the body tilt is within the safe limit.
        Returns False (and triggers emergency stop) if tilt is too high."""

        imu=self.hal.read_imu()
        tilt=max(abs(imu["roll"]),abs(imu["pitch"]))
        if tilt > MAX_TILT_DEG:
            self.emergency_stop()
            print(f"[SAFETY] Tilt limit exceeded ({tilt:.1f}°) — emergency stop.")
            return False

            
        return True
