import math
import time
import logging

try:
    import smbus2
    _SMBUS_AVAILABLE=True
except ImportError:
    _SMBUS_AVAILABLE=False

log=logging.getLogger(__name__)

# BUG FIX: was 0x68 (that's the device I2C address, not the register!)
# BUG FIX: was 0x38 (wrong register — correct is 0x3B)
_REG_PWR_MGMT_1   = 0x6B
_REG_ACCEL_XOUT_H = 0x3B  # 6 bytes: AX_H, AX_L, AY_H, AY_L, AZ_H, AZ_L

_REG_GYRO_XOUT_H=0x43 # 6 bytes: GX_H, GX_L, GY_H, GY_L, GZ_H, GZ_L

# Default ranges after power-on:
#   Accelerometer: ±2g  → LSB = 16384 counts/g
#   Gyroscope:     ±250°/s → LSB = 131 counts/(°/s)
_ACCEL_SCALE = 16384.0
_GYRO_SCALE  = 131.0
_G           = 9.80665     # m/s²


class MPU6050Imu:
    """
    Driver for the MPU-6050 6-axis IMU over I²C.

    Provides roll, pitch, yaw (from gyro integration), and raw accelerations.
    Call calibrate() once on flat ground before use.
    """

    def __init__(self,bus_num:int=1, addr:int=0x68):
        if not _SMBUS_AVAILABLE:
            raise RuntimeError(
                "smbus2 not installed or not on Linux. "
                "Run: uv add smbus2"
            )

        self._bus=smbus2.SMBus(bus_num)
        self._addr=addr

        self._bus.write_byte_data(self._addr,_REG_PWR_MGMT_1,0x00)
        time.sleep(0.1)

        # Calibration offsets (set by calibrate())
        self._ax_off = 0.0
        self._ay_off = 0.0
        self._az_off = 0.0
        self._gx_off = 0.0
        self._gy_off = 0.0

        # Gyro-integrated yaw (degrees)
        self._yaw        = 0.0
        self._last_time  = time.monotonic()

        log.info("[IMU] MPU-6050 ready on bus %d addr 0x%02X", bus_num, addr)

    def _read_raw_data(self,reg:int)->int:
        """Read a signed 16-bit value from two consecutive registers."""
        high=self._bus.read_byte_data(self._addr,reg)
        low=self._bus.read_byte_data(self._addr,reg+1)
        value=(high << 8) | low
        if value > 32767:
            value-=65536
        return value

    def _read_accel(self)->tuple[float,float,float]:
        """Return (ax, ay, az) in m/s²."""
        ax = self._read_raw_data(_REG_ACCEL_XOUT_H)     / _ACCEL_SCALE * _G
        ay = self._read_raw_data(_REG_ACCEL_XOUT_H + 2) / _ACCEL_SCALE * _G
        az = self._read_raw_data(_REG_ACCEL_XOUT_H + 4) / _ACCEL_SCALE * _G
        return ax - self._ax_off, ay - self._ay_off, az - self._az_off
        
    def _read_gyro(self)->tuple[float,float,float]:
        """Return (gx, gy, gz) in degrees/s."""
        gx=self._read_raw_data(_REG_GYRO_XOUT_H)/_GYRO_SCALE
        gy=self._read_raw_data(_REG_GYRO_XOUT_H +2)/_GYRO_SCALE
        gz=self._read_raw_data(_REG_GYRO_XOUT_H +4)/_GYRO_SCALE
        return gx-self._gx_off,gy-self._gy_off, gz

    def calibrate(self,samples:int=200)->None:
        """
        Average N readings on flat ground to find the zero offset.
        Keep the robot perfectly still during this call (~2 seconds).
        """
        log.info("[IMU] Calibrating — keep robot still...")
        ax_sum=ay_sum=az_sum=gx_sum=gy_sum=0.0

        for _ in range(samples):
            ax,ay,az=self._read_accel()
            gx,gy,_=self._read_gyro()
            ax_sum+=ax; ay_sum+=ay; az_sum+=az
            gx_sum+=gx; gy_sum+=gy
            time.sleep(0.01)
        
        self._ax_off=ax_sum/samples # should be ~0 on flat ground
        self._ay_off=ay_sum/samples # should be ~0 on flat ground
        self._az_off=az_sum/samples - _G # remove gravity (should be ~9.8)

        self._gx_off=gx_sum/samples
        self._gy_off=gy_sum/samples
        log.info("[IMU] Calibration done. Offsets: ax=%.3f ay=%.3f az=%.3f gx=%.3f gy=%.3f",
                 self._ax_off, self._ay_off, self._az_off, self._gx_off, self._gy_off)

    def read(self)->dict:
        """
        Return the current IMU reading.

        Keys match HardwareInterface.read_imu() exactly:
            roll   — tilt left/right  (degrees, +ve = right side down)
            pitch  — tilt front/back  (degrees, +ve = nose down)
            yaw    — heading          (degrees, integrated from gyro — drifts over time)
            ax, ay, az — acceleration (m/s²)
        """
        ax,ay,az=self._read_accel()
        gx,gy,gz=self._read_gyro()

        now=time.monotonic()
        dt=now-self._last_time
        self._last_time=now

        roll=math.degrees(math.atan2(ay,az))
        pitch=math.degrees(math.atan2(-ax,math.sqrt(ay**2+az**2)))

        self._yaw+=gz*dt
        return{
            "roll":  roll,
            "pitch": pitch,
            "yaw":   self._yaw,
            "ax":    ax,
            "ay":    ay,
            "az":    az + _G, 
        }

    def close(self)->None:
        self._bus.close()