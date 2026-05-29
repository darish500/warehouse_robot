#!/usr/bin/env python3
"""
scan_relay.py
Subscribes to /scan (published by Gazebo with frame_id=warehouse_robot/base_footprint/lidar_sensor)
Republishes to /scan_fixed with frame_id=lidar_link so SLAM can find it in TF.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan


class ScanRelayNode(Node):
    def __init__(self):
        super().__init__('scan_relay')
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.sub = self.create_subscription(LaserScan, '/scan', self.cb, qos)
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', qos)
        self.get_logger().info('scan_relay: /scan → /scan_fixed with frame_id=lidar_link')

    def cb(self, msg):
        msg.header.frame_id = 'lidar_link'
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
