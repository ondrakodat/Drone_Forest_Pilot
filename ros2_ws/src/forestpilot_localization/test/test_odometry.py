from nav_msgs.msg import Odometry

from forestpilot_localization.node import validate_odometry


def test_odometry_validates_frames_orientation_and_covariance():
    msg = Odometry(child_frame_id="base_link")
    msg.header.frame_id = "odom"
    assert not validate_odometry(msg, "odom", "base_link")
    assert validate_odometry(msg, "map", "base_link")
    msg.pose.pose.orientation.x = 2.0
    assert validate_odometry(msg, "odom", "base_link")
    msg.pose.pose.orientation.x = 0.0
    msg.twist.covariance[7] = -1.0
    assert validate_odometry(msg, "odom", "base_link")
