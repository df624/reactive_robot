#!/usr/bin/env python3
"""
Legacy prototype obstacle-avoidance controller.
The final assignment controller is reactive_robot/subsumption_node.py.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


STOP_DIST = 0.35
WARN_DIST = 0.70
LINEAR_VEL = 0.25
TURN_VEL = 0.8


class ReactiveNode(Node):
    def __init__(self):
        super().__init__('reactive_node')

        self.declare_parameter('stop_dist', STOP_DIST)
        self.declare_parameter('warn_dist', WARN_DIST)
        self.declare_parameter('linear_vel', LINEAR_VEL)
        self.declare_parameter('turn_vel', TURN_VEL)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self._scan_callback, qos
        )
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self._state = 'INIT'
        self.get_logger().warn(
            'Legacy prototype controller: final submission uses subsumption_node.py'
        )

    def _scan_callback(self, msg: LaserScan):
        stop_d = self.get_parameter('stop_dist').value
        warn_d = self.get_parameter('warn_dist').value
        lin_vel = self.get_parameter('linear_vel').value
        trn_vel = self.get_parameter('turn_vel').value

        regions = self._parse_regions(msg)
        front = regions['front']
        left = regions['left']
        right = regions['right']

        twist = Twist()

        if front <= stop_d:
            self._set_state('EMERGENCY')
            twist.linear.x = -lin_vel * 0.3
            twist.angular.z = trn_vel if left > right else -trn_vel
        elif front <= warn_d:
            self._set_state('TURN')
            twist.linear.x = 0.0
            twist.angular.z = trn_vel if left > right else -trn_vel
        else:
            self._set_state('FORWARD')
            twist.linear.x = lin_vel
            if left < warn_d * 0.8 and left < right:
                twist.angular.z = -trn_vel * 0.3
            elif right < warn_d * 0.8 and right < left:
                twist.angular.z = trn_vel * 0.3

        self.cmd_pub.publish(twist)

    def _parse_regions(self, msg: LaserScan) -> dict:
        """Return minimum distance in each angular region."""
        ranges = msg.ranges
        count = len(ranges)
        min_r = msg.range_min
        max_r = msg.range_max

        def safe(value):
            return value if (min_r < value < max_r) else max_r

        def region_min(angle_start_deg, angle_end_deg):
            start = int((math.radians(angle_start_deg) - msg.angle_min) / msg.angle_increment) % count
            end = int((math.radians(angle_end_deg) - msg.angle_min) / msg.angle_increment) % count
            if start <= end:
                values = [safe(ranges[index]) for index in range(start, end + 1)]
            else:
                values = (
                    [safe(ranges[index]) for index in range(start, count)]
                    + [safe(ranges[index]) for index in range(0, end + 1)]
                )
            return min(values) if values else max_r

        return {
            'front': region_min(-30, 30),
            'left': region_min(30, 90),
            'right': region_min(-90, -30),
        }

    def _set_state(self, state: str):
        if state != self._state:
            self.get_logger().info(f'State: {self._state} -> {state}')
            self._state = state


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
