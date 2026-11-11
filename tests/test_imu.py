import math
import pytest
from unittest.mock import MagicMock,patch,call

@pytest.fixture
def fake_imu():
    """
    Patch smbus2.SMBus so MPU6050Imu.__init__ doesn't need real hardware.
    Returns a (imu, mock_bus) pair.
    """
    with patch("src.drivers.mpu6050_imu._SMBUS_AVAILABLE", True), \
         patch("src.drivers.mpu6050_imu.smbus2") as mock_smbus2:

         mock_bus=MagicMock()
         mock_smbus2.SMBus.return_value=mock_bus

         from src.drivers.mpu6050_imu import MPU6050Imu
         imu=MPU6050Imu(bus_num=1,addr=0x68)
         yield imu, mock_bus

    
def test_init_wakes_chip(fake_imu):
    imu, bus = fake_imu
    # write_byte_data(addr, REG_PWR_MGMT_1=0x6B, 0x00) must have been called
    bus.write_byte_data.assert_called_once_with(0x68, 0x6B, 0x00)


# ── 2. read() returns all required keys ───────────────────────────────────────
def test_read_returns_required_keys(fake_imu):
    imu, bus = fake_imu
    # Make read_byte_data return 0 (flat, stationary)
    bus.read_byte_data.return_value = 0

    result = imu.read()
    for key in ("roll", "pitch", "yaw", "ax", "ay", "az"):
        assert key in result, f"Missing key: {key}"


# ── 3. Flat orientation gives near-zero roll and pitch ────────────────────────
def test_flat_gives_zero_tilt(fake_imu):
    imu, bus = fake_imu
    # Simulate: ax=0, ay=0, az=+1g (LSB = 16384 for ±2g range, 1g = 16384)
    # _read_raw_data reads HIGH byte then LOW byte from consecutive registers
    # For az = +1g: raw = +16384 → high=0x40, low=0x00
    # We'll return all zeros except az channel (registers 3B+4, 3B+5)
    # Easiest: mock _read_raw_data directly
    imu._read_raw_data = lambda reg: 16384 if reg == 0x3F else 0  # 0x3F = AZ_H

    result = imu.read()
    assert abs(result["roll"])  < 1.0, f"Roll should be ~0, got {result['roll']}"
    assert abs(result["pitch"]) < 1.0, f"Pitch should be ~0, got {result['pitch']}"


# ── 4. 90° tilt gives ~90° roll ───────────────────────────────────────────────
def test_sideways_tilt_gives_90_roll(fake_imu):
    imu, bus = fake_imu
    # Simulate: ay=+1g (tipped right), az=0
    # atan2(ay, az) = atan2(+1, 0) = 90°
    imu._read_raw_data = lambda reg: 16384 if reg == 0x3D else 0  # 0x3D = AY_H

    result = imu.read()
    assert abs(result["roll"] - 90.0) < 2.0, f"Expected ~90°, got {result['roll']}"