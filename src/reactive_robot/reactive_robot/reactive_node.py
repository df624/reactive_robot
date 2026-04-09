#!/usr/bin/env python3
"""
Reactive Robot Node — Obstacle Avoidance
-----------------------------------------
Behavior (priority-based):
  1. EMERGENCY STOP  — obstacle closer than STOP_DIST in front
  2. TURN AWAY       — obstacle closer than WARN_DIST in front arc
  3. MOVE FORWARD    — clear path ahead

The laser scan is divided into three regions:
  - front : ±30° around heading
  - left  : 30°–90° to the left
  - right : 30°–90° to the right
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


STOP_DIST = 0.35   # metres — emergency stop threshold
WARN_DIST = 0.70   # metres — start turning threshold
LINEAR_VEL = 0.25  # m/s   — cruising speed
TURN_VEL   = 0.8   # rad/s — turning speed


class ReactiveNode(Node):
    def __init__(self):
        super().__init__('reactive_node')

        # Parameters (can be overridden via ros2 param set)
        self.declare_parameter('stop_dist',  STOP_DIST)
        self.declare_parameter('warn_dist',  WARN_DIST)
        self.declare_parameter('linear_vel', LINEAR_VEL)
        self.declare_parameter('turn_vel',   TURN_VEL)

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.BEST_EFFORT)

        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self._scan_callback, qos)
        self.cmd_pub  = self.create_publisher(Twist, 'cmd_vel', 10)

        self._state = 'INIT'
        self.get_logger().info('ReactiveNode started — waiting for laser scan…')

    # ------------------------------------------------------------------
    def _scan_callback(self, msg: LaserScan):
        stop_d  = self.get_parameter('stop_dist').value
        warn_d  = self.get_parameter('warn_dist').value
        lin_vel = self.get_parameter('linear_vel').value
        trn_vel = self.get_parameter('turn_vel').value

        regions = self._parse_regions(msg)
        front  = regions['front']
        left   = regions['left']
        right  = regions['right']

        twist = Twist()

        if front <= stop_d:
            # Emergency: back up a tiny bit and turn
            self._set_state('EMERGENCY')
            twist.linear.x  = -lin_vel * 0.3
            twist.angular.z = trn_vel if left > right else -trn_vel

        elif front <= warn_d:
            # Obstacle ahead — turn toward the more open side
            self._set_state('TURN')
            twist.linear.x  = 0.0
            twist.angular.z = trn_vel if left > right else -trn_vel

        else:
            # Open road — go forward, apply gentle bias if one side is tight
            self._set_state('FORWARD')
            twist.linear.x = lin_vel
            if left < warn_d * 0.8 and left < right:
                # Drifting close to left wall — nudge right
                twist.angular.z = -trn_vel * 0.3
            elif right < warn_d * 0.8 and right < left:
                # Drifting close to right wall — nudge left
                twist.angular.z = trn_vel * 0.3

        self.cmd_pub.publish(twist)

    # ------------------------------------------------------------------
    def _parse_regions(self, msg: LaserScan) -> dict:
        """
        Return minimum distance in each angular region.
        Angles are measured from straight ahead (index 0 = 0 rad).
        """
        ranges = msg.ranges
        n      = len(ranges)
        min_r  = msg.range_min
        max_r  = msg.range_max

        def safe(r):
            return r if (min_r < r < max_r) else max_r

        def region_min(angle_start_deg, angle_end_deg):
            i_start = int((math.radians(angle_start_deg) - msg.angle_min)
                          / msg.angle_increment) % n
            i_end   = int((math.radians(angle_end_deg)   - msg.angle_min)
                          / msg.angle_increment) % n
            if i_start <= i_end:
                vals = [safe(ranges[i]) for i in range(i_start, i_end + 1)]
            else:
                vals = ([safe(ranges[i]) for i in range(i_start, n)] +
                        [safe(ranges[i]) for i in range(0, i_end + 1)])
            return min(vals) if vals else max_r

        return {
            'front': region_min(-30, 30),
            'left':  region_min(30,  90),
            'right': region_min(-90, -30),
        }

    # ------------------------------------------------------------------
    def _set_state(self, state: str):
        if state != self._state:
            self.get_logger().info(f'State: {self._state} → {state}')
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
