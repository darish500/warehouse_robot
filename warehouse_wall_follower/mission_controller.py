#!/usr/bin/env python3
"""
mission_controller.py
=====================
Autonomous warehouse delivery mission controller.

MISSION LOOP:
  1. Navigate to PICKUP station
  2. Wait 3 seconds (simulate picking up cargo)
  3. Navigate to DROPOFF station
  4. Wait 3 seconds (simulate dropping cargo)
  5. Choose next pickup/dropoff pair
  6. Repeat forever

STATIONS (in warehouse.sdf coordinate frame):
  Pickup stations  — along the north corridor (y = +3.0)
  Dropoff stations — along the south corridor (y = -3.0)

TOPICS PUBLISHED:
  /mission_status  (std_msgs/String) — current mission JSON
  /cargo_state     (std_msgs/Bool)   — true = carrying cargo
"""

import json
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class MissionControllerNode(Node):

    # Pickup stations: (name, x, y, yaw_deg)
    PICKUP_STATIONS = [
        ('PICKUP-A',  -12.0,  3.0,   0.0),
        ('PICKUP-B',   -4.0,  3.0,   0.0),
        ('PICKUP-C',    4.0,  3.0, 180.0),
        ('PICKUP-D',   12.0,  3.0, 180.0),
    ]

    # Dropoff stations: (name, x, y, yaw_deg)
    DROPOFF_STATIONS = [
        ('DROPOFF-1', -12.0, -3.0, 180.0),
        ('DROPOFF-2',  -4.0, -3.0, 180.0),
        ('DROPOFF-3',   4.0, -3.0,   0.0),
        ('DROPOFF-4',  12.0, -3.0,   0.0),
    ]

    def __init__(self):
        super().__init__('mission_controller')

        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self._status_pub = self.create_publisher(String, '/mission_status', 10)
        self._cargo_pub  = self.create_publisher(Bool,   '/cargo_state',    10)

        self._carrying  = False
        self._mission_n = 0
        self._station_idx = 0

        # Wait for Nav2 to come up, then start mission loop
        self.create_timer(2.0, self._check_nav_ready)
        self._nav_ready  = False
        self._nav_check_count = 0

        self.get_logger().info('MissionController ready. Waiting for Nav2...')

    def _check_nav_ready(self):
        self._nav_check_count += 1
        if self._nav_client.wait_for_server(timeout_sec=1.0):
            self._nav_ready = True
            self.get_logger().info('Nav2 ready! Starting warehouse missions.')
            self.destroy_timer(self._check_nav_ready)
            self._run_next_mission()
        else:
            if self._nav_check_count % 5 == 0:
                self.get_logger().info(
                    f'Waiting for Nav2 action server... ({self._nav_check_count}s)')

    def _run_next_mission(self):
        idx     = self._station_idx % len(self.PICKUP_STATIONS)
        pickup  = self.PICKUP_STATIONS[idx]
        dropoff = self.DROPOFF_STATIONS[idx]
        self._station_idx += 1
        self._mission_n   += 1

        self.get_logger().info(
            f'=== MISSION {self._mission_n} === '
            f'{pickup[0]} → {dropoff[0]}'
        )
        self._publish_status('NAVIGATING_TO_PICKUP', pickup[0], dropoff[0])

        # Navigate to pickup
        self._navigate_to(
            pickup[1], pickup[2], pickup[3],
            callback=lambda: self._arrived_at_pickup(pickup, dropoff)
        )

    def _arrived_at_pickup(self, pickup, dropoff):
        self.get_logger().info(
            f'Arrived at {pickup[0]}. Loading cargo...')
        self._publish_status('LOADING', pickup[0], dropoff[0])
        self._set_cargo(True)

        # Wait 3 seconds, then navigate to dropoff
        self.create_timer(3.0,
            lambda: self._go_to_dropoff(pickup, dropoff))

    def _go_to_dropoff(self, pickup, dropoff):
        self.destroy_timer(self._go_to_dropoff)
        self.get_logger().info(
            f'Cargo loaded. Navigating to {dropoff[0]}...')
        self._publish_status('NAVIGATING_TO_DROPOFF', pickup[0], dropoff[0])

        self._navigate_to(
            dropoff[1], dropoff[2], dropoff[3],
            callback=lambda: self._arrived_at_dropoff(pickup, dropoff)
        )

    def _arrived_at_dropoff(self, pickup, dropoff):
        self.get_logger().info(
            f'Arrived at {dropoff[0]}. Unloading cargo...')
        self._publish_status('UNLOADING', pickup[0], dropoff[0])
        self._set_cargo(False)

        # Wait 3 seconds, then start next mission
        def _next():
            self.get_logger().info('Cargo delivered! Starting next mission.')
            self._run_next_mission()

        self.create_timer(3.0, _next)

    def _navigate_to(self, x, y, yaw_deg, callback):
        """Send a NavigateToPose goal and call callback on success."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0

        yaw_rad = math.radians(yaw_deg)
        goal.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        self.get_logger().info(
            f'Navigating to ({x:.1f}, {y:.1f}) yaw={yaw_deg:.0f}°')

        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f: self._goal_response(f, callback))

    def _goal_response(self, future, callback):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by Nav2!')
            # Retry after 5 seconds
            self.create_timer(5.0, lambda: callback())
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._nav_result(f, callback))

    def _nav_result(self, future, callback):
        result = future.result()
        status = result.status
        if status == 4:  # SUCCEEDED
            self.get_logger().info('Navigation succeeded!')
            callback()
        else:
            self.get_logger().warning(
                f'Navigation failed with status {status}. Retrying in 3s...')
            self.create_timer(3.0, lambda: callback())

    def _set_cargo(self, carrying: bool):
        self._carrying = carrying
        msg = Bool()
        msg.data = carrying
        self._cargo_pub.publish(msg)

    def _publish_status(self, state, pickup, dropoff):
        status = {
            'mission':   self._mission_n,
            'state':     state,
            'pickup':    pickup,
            'dropoff':   dropoff,
            'carrying':  self._carrying,
        }
        msg = String()
        msg.data = json.dumps(status)
        self._status_pub.publish(msg)
        self.get_logger().info(
            f'[MISSION {self._mission_n}] {state} | '
            f'cargo={"YES" if self._carrying else "NO"}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
