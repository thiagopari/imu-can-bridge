"""Local ROS smoke: virtual bus input produces a sensor_msgs/Imu sample."""
import os
os.environ.setdefault("ROS_LOG_DIR", "/tmp/imu_can/ros_log")
import time
import can
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from diagnostic_msgs.msg import DiagnosticArray
from imu_can.codec import ImuCodec
from ros.imu_can_bridge import ImuCanBridge


def main():
    rclpy.init()
    channel = f"imu-ros-smoke-{time.monotonic_ns()}"
    bridge = ImuCanBridge()
    bridge.bus.shutdown()
    bridge.bus = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
    probe = Node("imu_can_smoke_probe")
    got = []
    diagnostics = []
    probe.create_subscription(Imu, "imu/data", got.append, 10)
    probe.create_subscription(DiagnosticArray, "/diagnostics", diagnostics.append, 10)
    sender = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
    codec = ImuCodec()
    sender.send(codec.encode("IMU_STATUS", {"CAL_SYS": 3, "CAL_GYRO": 3, "CAL_ACCEL": 3,
        "CAL_MAG": 3, "Mode": 12, "Error": 0, "Uptime_ms": 1}))
    sender.send(codec.encode("IMU_GYRO", {"G_X": 0, "G_Y": 0, "G_Z": .5}))
    sender.send(codec.encode("IMU_ACCEL", {"A_X": 0, "A_Y": 0, "A_Z": 9.81}))
    sender.send(codec.encode("IMU_QUAT", {"Q_W": 1, "Q_X": 0, "Q_Y": 0, "Q_Z": 0}))
    deadline = time.monotonic() + 3
    try:
        while time.monotonic() < deadline and (not got or not diagnostics):
            rclpy.spin_once(bridge, timeout_sec=0.01)
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert got, "bridge did not publish imu/data on the virtual bus"
        assert got[0].orientation.w == 1.0
        assert got[0].angular_velocity.z == .5
        assert got[0].linear_acceleration.z == 9.81
        assert len(got[0].orientation_covariance) == 9 and got[0].orientation_covariance[0] > 0
        assert diagnostics and diagnostics[-1].status
    finally:
        sender.shutdown()
        probe.destroy_node()
        bridge.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
