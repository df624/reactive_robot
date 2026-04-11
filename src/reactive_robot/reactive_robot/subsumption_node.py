#!/usr/bin/env python3
"""
ROS2 wrapper for the reactive subsumption controller.
The only persistent behaviour state is the wall-follow PID.
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
import time

import reactive_robot.behaviors as B
from reactive_robot.pid import PID


class SubsumptionNode(Node):

    def __init__(self):
        super().__init__('subsumption_node')

        self.wall_pid = PID(
            kp=B.WALL_KP,
            ki=B.WALL_KI,
            kd=B.WALL_KD,
            output_min=-B.MAX_ANGULAR_VEL,
            output_max=B.MAX_ANGULAR_VEL,
        )

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', lambda msg: self._scan_cb(msg, '/scan'), qos
        )
        self.scan_world_sub = self.create_subscription(
            LaserScan, '/scan_world', lambda msg: self._scan_cb(msg, '/scan_world'), qos
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = self.create_publisher(Bool, '/goal_reached', 10)
        self.loop_time_pub = self.create_publisher(Float32, '/control_loop_ms', 20)

        self._active_scan_source = None
        self._scan_count = 0
        self._goal_reached = False
        self.create_timer(5.0, self._watchdog)
        self.get_logger().info('SubsumptionNode ready - waiting for /scan ...')

    def _watchdog(self):
        if self._scan_count == 0:
            self.get_logger().warn(
                'No scan received yet on /scan or /scan_world; check bridge and lidar sensor'
            )
            return
        self.get_logger().info(
            f'Scan OK from {self._active_scan_source} ({self._scan_count} msgs received so far)'
        )

    def _scan_cb(self, msg: LaserScan, source: str):
        if self._active_scan_source is None:
            self._active_scan_source = source
            self.get_logger().info(f'Using lidar source {source}')
        elif source != self._active_scan_source:
            return

        loop_started = time.perf_counter()
        self._scan_count += 1
        dt = msg.scan_time if msg.scan_time > 0.0 else 0.05

        regions = B.parse_scan(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
        )
        in_circle = B.inside_circle(regions)

        linear, angular, layer_name = (
            B.layer_stop(regions, in_circle)
            or B.layer_orient(regions, in_circle)
            or B.layer_seek_centre(regions, in_circle)
            or B.layer_wall_follow(regions, in_circle, self.wall_pid, dt)
            or B.layer_approach_wall(regions, in_circle)
            or B.layer_wander(regions, dt)
        )

        twist = Twist()
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        self.cmd_pub.publish(twist)

        if layer_name == 'STOP' and not self._goal_reached:
            self._goal_reached = True
            self.goal_pub.publish(Bool(data=True))
            self.get_logger().info('GOAL REACHED - centred and oriented inside the bowl.')
        self.get_logger().debug(
            f'[{layer_name}] inside={in_circle} lin={linear:.3f} ang={angular:.3f}'
        )
        self.loop_time_pub.publish(
            Float32(data=float((time.perf_counter() - loop_started) * 1000.0))
        )


def main(args=None):
    rclpy.init(args=args)
    node = SubsumptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
        except Exception:
            pass
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
