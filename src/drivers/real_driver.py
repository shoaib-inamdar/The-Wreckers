from src.hal.interface import HardwareInterface


class RealDriver(HardwareInterface):
    """
    Future driver for the physical Raspberry Pi robot.
    Stubs raise NotImplementedError so accidental use fails clearly,
    not mysteriously.
    """

    def set_motor_speeds(self,left:float,right:float,back:float)->None:
        raise NotImplementedError("Real hardware not connected yet")

    def read_imu(self) -> dict:
        raise NotImplementedError("Real hardware not connected yet")

    def get_camera_frame(self):
        raise NotImplementedError("Real hardware not connected yet")

    def shutdown(self) -> None:
        raise NotImplementedError("Real hardware not connected yet")