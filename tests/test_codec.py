import can
import pytest
from imu_can.codec import ImuCodec, FrameValidationError, crc8_j1850


def test_crc8_j1850_check_value():
    assert crc8_j1850(b"123456789") == 0x4B


def test_dbc_round_trip_quaternion_and_metadata():
    tx, rx = ImuCodec(), ImuCodec()
    message = tx.encode("IMU_QUAT", {"Q_W": 1.0, "Q_X": -0.5, "Q_Y": 0.25, "Q_Z": 0.0})
    assert not message.is_fd and len(message.data) == 8
    decoded = rx.decode(message)
    assert decoded.counter == 0
    assert decoded.signals["Q_W"] == pytest.approx(1.0, abs=2.5e-4)
    assert decoded.signals["Q_X"] == pytest.approx(-0.5, abs=2.5e-4)
    assert decoded.signals["Q_Y"] == pytest.approx(0.25, abs=2.5e-4)
    for name in ("IMU_GYRO", "IMU_ACCEL", "IMU_STATUS"):
        values = {"IMU_GYRO": {"G_X": 0, "G_Y": 0, "G_Z": 0},
                  "IMU_ACCEL": {"A_X": 0, "A_Y": 0, "A_Z": 0},
                  "IMU_STATUS": {"CAL_SYS": 0, "CAL_GYRO": 0, "CAL_ACCEL": 0, "CAL_MAG": 0, "Mode": 12, "Error": 0, "Uptime_ms": 0}}[name]
        msg = tx.encode(name, values)
        assert len(msg.data) == 8 and not msg.is_fd


def test_counter_is_rolling_nibble_and_checked():
    tx, rx = ImuCodec(), ImuCodec()
    name, values = "IMU_STATUS", {"CAL_SYS": 3, "CAL_GYRO": 3, "CAL_ACCEL": 3, "CAL_MAG": 3,
                                   "Mode": 12, "Error": 0, "Uptime_ms": 9}
    for expected in range(17):
        decoded = rx.decode(tx.encode(name, values))
        assert decoded.counter == (expected & 15)
    skipped = rx.decode(tx.encode(name, values, counter=3))
    assert skipped.lost == 2
    with pytest.raises(FrameValidationError, match="repeated counter"):
        rx.decode(tx.encode(name, values, counter=3))
