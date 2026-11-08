from src.drivers.sim_driver import SimDriver


def test_set_motor_speeds_stores_values():
    """set_motor_speeds() must remember the values it was given."""
    sim = SimDriver()
    sim.set_motor_speeds(0.5, -0.3, 0.0)
    assert sim.last_speeds == (0.5, -0.3, 0.0)


def test_read_imu_returns_correct_structure():
    """read_imu() must return a dict with the right keys and gravity on az."""
    sim = SimDriver()
    imu = sim.read_imu()

    assert isinstance(imu, dict)      
    assert "pitch" in imu             
    assert imu["pitch"] == 0.0         
    assert imu["az"] == 9.81           


def test_get_camera_frame_correct_shape():
    """get_camera_frame() must return a valid 640×480 RGB uint8 array."""
    sim = SimDriver()
    frame = sim.get_camera_frame()

    assert frame is not None
    assert frame.shape == (480, 640, 3)   
    assert frame.dtype.name == "uint8"    


def test_shutdown_zeros_all_motors():
    """shutdown() must stop all motors even if they were running."""
    sim = SimDriver()
    sim.set_motor_speeds(1.0, 1.0, 1.0)
    assert sim.last_speeds == (1.0, 1.0, 1.0)

    sim.shutdown()
    assert sim.last_speeds == (0.0, 0.0, 0.0)