import numpy
from src.hal.interface import HardwareInterface

class SimDriver(HardwareInterface):
    """
    Fake hardware driver for simulation and testing.
    Returns safe dummy data. Never touches real hardware.
    Used in every phase until the Raspberry Pi arrives.
    """
    def __init__(self):
        self.last_speeds=(0.0,0.0,0.0)
        print("[SIM] SimDriver ready — no real hardware connected.")

    def set_motor_speeds(self,wheel_b:float,wheel_l:float,wheel_r:float)->None:
        self.last_speeds=(wheel_b,wheel_l,wheel_r)
        print(f"[SIM] Motors → B={wheel_b:.2f}  L={wheel_l:.2f}  R={wheel_r:.2f}")

    def read_imu(self)->dict:
        return{
            "roll":  0.0,
            "pitch": 0.0,
            "yaw":   0.0,
            "ax":    0.0,
            "ay":    0.0,
            "az":    9.81,
        }

    def get_camera_frame(self)->numpy.ndarray:
        return numpy.zeros((480,640,3),dtype=numpy.uint8)
    
    def shutdown(self)->None:
        self.last_speeds=(0.0,0.0,0.0)
        print("[SIM] Shutdown called — all motors stopped.")

    def update_display(self,mode:str,battery_v:float)->None:
        print(f"[DISPLAY] Mode: {mode:<10}  Battery: {battery_v:.1f} V")