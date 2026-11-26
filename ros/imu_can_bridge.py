"""ROS 2 bridge for the virtual CAN protocol; not yet run on hardware."""
from __future__ import annotations
import os
import time
import can
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from imu_can.receiver import ImuReceiver
from imu_can.health import HealthState


class ImuCanBridge(Node):
    def __init__(self):
        super().__init__("imu_can_bridge")
        self.declare_parameter("interface", "virtual")
        self.declare_parameter("channel", "imu-can")
        filters = [{"can_id": ident, "can_mask": 0x7FF, "extended": False}
                   for ident in range(0x100, 0x104)]
        self.bus = can.Bus(interface=self.get_parameter("interface").value,
                           channel=self.get_parameter("channel").value,
                           can_filters=filters)
        self.receiver = ImuReceiver()
        self.health = self.receiver.health
        self._last_heartbeat = time.monotonic()
        self._last_sample = {}
        self.declare_parameter("orientation_variance", 0.01)
        self.declare_parameter("angular_velocity_variance", 0.0009)
        self.declare_parameter("linear_acceleration_variance", 0.01)
        self.imu_pub = self.create_publisher(Imu, "imu/data", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.timer = self.create_timer(0.001, self._poll)
        self.diag_timer = self.create_timer(0.1, self._diagnostics)

    def _poll(self):
        previous_heartbeat = self.receiver.last_heartbeat_time
        produced = self.receiver.poll(self.bus)
        if self.receiver.last_heartbeat_time != previous_heartbeat:
            self._last_heartbeat = self.receiver.last_heartbeat_time
        for sample in produced:
            self._publish(sample)

    def _publish(self, q):
        if self.health.state != HealthState.OK:
            return
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        msg.orientation.w, msg.orientation.x = q["Q_W"], q["Q_X"]
        msg.orientation.y, msg.orientation.z = q["Q_Y"], q["Q_Z"]
        msg.angular_velocity.x = q.get("G_X", 0.0)
        msg.angular_velocity.y = q.get("G_Y", 0.0)
        msg.angular_velocity.z = q.get("G_Z", 0.0)
        msg.linear_acceleration.x = q.get("A_X", 0.0)
        msg.linear_acceleration.y = q.get("A_Y", 0.0)
        msg.linear_acceleration.z = q.get("A_Z", 0.0)
        for field, param in (("orientation_covariance", "orientation_variance"),
                             ("angular_velocity_covariance", "angular_velocity_variance"),
                             ("linear_acceleration_covariance", "linear_acceleration_variance")):
            variance = float(self.get_parameter(param).value)
            setattr(msg, field, [variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, variance])
        self.imu_pub.publish(msg)

    def _diagnostics(self):
        if time.monotonic() - self._last_heartbeat >= 0.1:
            missed = int((time.monotonic() - self._last_heartbeat) / 0.1)
            self.receiver.tick(max(1, missed))
            self._last_heartbeat = time.monotonic() - (time.monotonic() - self._last_heartbeat) % 0.1
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        status.name, status.hardware_id = "imu_can_bridge", "imu_can"
        status.level = DiagnosticStatus.OK if self.health.state == HealthState.OK else DiagnosticStatus.ERROR
        status.message = self.health.state.value
        status.values = [KeyValue(key=key, value=str(value)) for key, value in {
            "counter_gaps": self.health.counter_gaps, "bad_frames": self.health.bad_frames,
            "missed_heartbeats": self.health.missed_heartbeats,
            "lost_frames": self.health.lost_frames, "foreign_frames": self.health.foreign_frames,
        }.items()]
        arr.status = [status]
        self.diag_pub.publish(arr)

    def destroy_node(self):
        self.bus.shutdown()
        return super().destroy_node()


def main(args=None):
    os.environ.setdefault("ROS_LOG_DIR", "/tmp/imu_can/ros_log")
    rclpy.init(args=args)
    node = ImuCanBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
