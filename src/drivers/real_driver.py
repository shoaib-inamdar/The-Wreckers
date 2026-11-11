import logging
from src.hal.interface import HardwareInterface
from src.drivers.mpu6050_imu import MPU6050Imu
from config.settings import MPU6050_I2C_ADDR,MPU6050_I2C_BUS

log=logging.getLogger(__name__)

class RealDriver(HardwareInterface):
    """
     Driver for the physical Raspberry Pi robot.
    - IMU: MPU-6050 over I2C
    - Motors: pigpio PWM
    - Camera: picamera2 
    - Display: luma.oled SSD1306 
    """

    def __init__(self):
        self._imu=MPU6050Imu(bus_num=MPU6050_I2C_BUS,addr=MPU6050_I2C_ADDR)
        self._imu.calibrate()
        log.info("[REAL] RealDriver ready. IMU calibrated.")


    def set_motor_speeds(self,wheel_b:float,wheel_l:float,wheel_r:float)->None:
        raise NotImplementedError("Real hardware not connected yet")

    def read_imu(self) -> dict:
        return self._imu.read()

    def get_camera_frame(self):
        raise NotImplementedError("Real hardware not connected yet")

    def shutdown(self) -> None:
        self._imu.close()
        log.info("[REAL] RealDriver shut down.")

    def update_display(self, mode: str, battery_v: float) -> None:
        raise NotImplementedError("Real display driver not implemented yet — Phase 10")