from sensor_msgs.msg import Imu

from forestpilot_sensors.node import validate_imu


def test_imu_frame_and_measurements():
    msg = Imu()
    msg.header.frame_id = "imu_link"
    assert not validate_imu(msg, "imu_link")
    assert validate_imu(msg, "different")
    msg.linear_acceleration.z = float("nan")
    assert validate_imu(msg, "imu_link")
    msg.linear_acceleration.z = 9.81
    msg.orientation.w = 0.0
    assert validate_imu(msg, "imu_link")
    msg.orientation_covariance[0] = -1.0
    assert not validate_imu(msg, "imu_link")
