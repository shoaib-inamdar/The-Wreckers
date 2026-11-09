from src.hal.interface import HardwareInterface


class RealDriver(HardwareInterface):
    """
    Future driver for the physical Raspberry Pi robot.
    Stubs raise NotImplementedError so accidental use fails clearly,
    not mysteriously.
    """

    def set_motor_speeds(self,wheel_b:float,wheel_l:float,wheel_r:float)->None:
        raise NotImplementedError("Real hardware not connected yet")

    def read_imu(self) -> dict:
        raise NotImplementedError("Real hardware not connected yet")

    def get_camera_frame(self):
        raise NotImplementedError("Real hardware not connected yet")

    def shutdown(self) -> None:
        raise NotImplementedError("Real hardware not connected yet")

    def update_display(self, mode: str, battery_v: float) -> None:
        raise NotImplementedError("Real display driver not implemented yet — Phase 10")