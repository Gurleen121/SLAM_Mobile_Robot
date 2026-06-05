#!/usr/bin/env python3
"""Relay node: rewrites LaserScan frame_id so slam_toolbox can find it in the TF tree.

Ignition Gazebo collapses fixed URDF joints → sensor ends up in base_footprint →
scan arrives with frame_id 'mr_robot/base_footprint/lidar', which doesn't exist
in robot_state_publisher's TF tree.  We overwrite it with 'laser_frame', which does.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data

# Publish /scan with Reliable QoS so all subscribers work:
# - SLAM toolbox (sensor_data = Best Effort) ← Reliable pub + Best Effort sub is compatible
# - Nav2 costmap (Reliable) ← needs Reliable pub
# - RViz LaserScan (Best Effort) ← compatible
_PUB_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


class ScanFrameFixer(Node):
    def __init__(self):
        super().__init__('scan_frame_fixer')
        self.declare_parameter('target_frame', 'laser_frame')
        self._frame = self.get_parameter('target_frame').value
        self._pub = self.create_publisher(LaserScan, '/scan', _PUB_QOS)
        self.create_subscription(LaserScan, '/scan_raw', self._cb, qos_profile_sensor_data)
        self._count = 0
        self.create_timer(5.0, self._heartbeat)
        self.get_logger().info(
            f'ScanFrameFixer ready: /scan_raw → /scan  (frame_id → "{self._frame}")')

    def _cb(self, msg: LaserScan):
        msg.header.frame_id = self._frame
        self._pub.publish(msg)
        self._count += 1

    def _heartbeat(self):
        if self._count == 0:
            self.get_logger().warn(
                'ScanFrameFixer: 0 scans received in last 5s — '
                'Gazebo sensor may not be publishing (check OGRE/EGL errors)')
        else:
            self.get_logger().info(
                f'ScanFrameFixer: forwarded {self._count} scans in last 5s ✓')
        self._count = 0


def main(args=None):
    rclpy.init(args=args)
    node = ScanFrameFixer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
