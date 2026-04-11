#!/usr/bin/env python3
"""
Legacy prototype wall-follow controller.

This node is kept only as an intermediate reference implementation.
The final assignment controller is reactive_robot/subsumption_node.py.

A reactive wall-following behavior based on the laser scan.

States:
  FIND_WALL   — no wall detected nearby; move forward until one appears
  TURN_LEFT   — wall detected in front; turn left to align
  FOLLOW_WALL — wall on the right; maintain set-point distance

Parameters:
  wall_dist     (float, default 0.5)  — desired distance to right wall (m)
  dist_margin   (float, default 0.15) — acceptable error around wall_dist (m)
  linear_vel    (float, default 0.20) — forward speed (m/s)
  turn_vel      (float, default 0.5)  — turning speed (rad/s)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class WallFollowerNode(Node):
    def __init__(self):
        super().__init__('wall_follower_node')

        self.declare_parameter('wall_dist',   0.5)
        self.declare_parameter('dist_margin', 0.15)
        self.declare_parameter('linear_vel',  0.20)
        self.declare_parameter('turn_vel',    0.5)

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT)

        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self._scan_callback, qos)
        self.cmd_pub  = self.create_publisher(Twist, 'cmd_vel', 10)

        self._state = 'FIND_WALL'
        self.get_logger().warn(
            'Legacy prototype controller: final submission uses subsumption_node.py'
        )

    # ------------------------------------------------------------------
    def _scan_callback(self, msg: LaserScan):
        wall_d   = self.get_parameter('wall_dist').value
        margin   = self.get_parameter('dist_margin').value
        lin_vel  = self.get_parameter('linear_vel').value
        trn_vel  = self.get_parameter('turn_vel').value

        regions = self._parse_regions(msg)
        front = regions['front']
        right = regions['right']
        front_right = regions['front_right']

        twist = Twist()

        # State machine
        if self._state == 'FIND_WALL':
            if front < wall_d * 2.0:
                self._transition('TURN_LEFT')
            else:
                twist.linear.x = lin_vel

        elif self._state == 'TURN_LEFT':
            if front > wall_d * 2.0 and right < wall_d * 3.0:
                self._transition('FOLLOW_WALL')
            else:
                twist.angular.z = trn_vel

        elif self._state == 'FOLLOW_WALL':
            if front < wall_d * 1.5 or front_right < wall_d:
                # Wall in front or front-right, need to turn left
                twist.angular.z = trn_vel
            elif right < wall_d - margin:
                # Too close to right wall — steer left
                twist.linear.x  = lin_vel * 0.8
                twist.angular.z = trn_vel * 0.5
            elif right > wall_d + margin:
                # Drifting away from right wall — steer right
                if right > wall_d * 3.0:
                    self._transition('FIND_WALL')
                else:
                    twist.linear.x  = lin_vel * 0.8
                    twist.angular.z = -trn_vel * 0.5
            else:
                # On track — go straight
                twist.linear.x = lin_vel

        self.cmd_pub.publish(twist)

    # ------------------------------------------------------------------
    def _parse_regions(self, msg: LaserScan) -> dict:
        ranges = msg.ranges
        n = len(ranges)
        min_r = msg.range_min
        max_r = msg.range_max

        def safe(r):
            return r if (min_r < r < max_r) else max_r

        def region_min(a_start_deg, a_end_deg):
            i_s = int((math.radians(a_start_deg) - msg.angle_min)
                      / msg.angle_increment) % n
            i_e = int((math.radians(a_end_deg)   - msg.angle_min)
                      / msg.angle_increment) % n
            if i_s <= i_e:
                vals = [safe(ranges[i]) for i in range(i_s, i_e + 1)]
            else:
                vals = ([safe(ranges[i]) for i in range(i_s, n)] +
                        [safe(ranges[i]) for i in range(0, i_e + 1)])
            return min(vals) if vals else max_r

        return {
            'front':       region_min(-30, 30),
            'front_right': region_min(-60, -30),
            'right':       region_min(-90, -60),
            'left':        region_min(60,  90),
        }

    # ------------------------------------------------------------------
    def _transition(self, new_state: str):
        self.get_logger().info(f'State: {self._state} → {new_state}')
        self._state = new_state


def main(args=None):
    rclpy.init(args=args)
    node = WallFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
