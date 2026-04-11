#!/usr/bin/env python3
"""
Log per-run metrics for article/report tables.

This node is analysis-only: it subscribes to runtime topics and writes a JSON
summary after the run, but it never feeds information back into the controller.
"""

import json
import math
import os
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


STUCK_CMD_LINEAR_MIN = 0.05
STUCK_CMD_ANGULAR_MIN = 0.20
STUCK_ACTUAL_LINEAR_MAX = 0.02
STUCK_ACTUAL_ANGULAR_MAX = 0.05
STUCK_EVENT_MIN_DURATION = 1.0


class RunningStats:
    """Constant-memory running statistics."""

    def __init__(self):
        self.count = 0
        self.total = 0.0
        self.total_sq = 0.0
        self.min = None
        self.max = None

    def add(self, value: float):
        if not math.isfinite(value):
            return
        self.count += 1
        self.total += value
        self.total_sq += value * value
        self.min = value if self.min is None else min(self.min, value)
        self.max = value if self.max is None else max(self.max, value)

    def as_dict(self):
        if self.count == 0:
            return {
                'count': 0,
                'mean': None,
                'std': None,
                'min': None,
                'max': None,
            }

        mean = self.total / self.count
        variance = max(0.0, self.total_sq / self.count - mean * mean)
        return {
            'count': self.count,
            'mean': mean,
            'std': math.sqrt(variance),
            'min': self.min,
            'max': self.max,
        }


class RunMetricsLogger(Node):

    def __init__(self):
        super().__init__('run_metrics_logger')

        self.declare_parameter('output_json', '')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_theta', 0.0)

        output_json = self.get_parameter('output_json').value
        if not output_json:
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            output_json = os.path.join(os.getcwd(), 'results', 'metrics', f'metrics_{stamp}.json')

        self._output_path = Path(output_json).expanduser().resolve()
        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        self._wrote_summary = False
        self._spawn_x = float(self.get_parameter('spawn_x').value)
        self._spawn_y = float(self.get_parameter('spawn_y').value)
        self._spawn_theta = float(self.get_parameter('spawn_theta').value)

        self._active_scan_source = None
        self._scan_count = 0
        self._scan_period_ms = RunningStats()
        self._compute_loop_ms = RunningStats()

        self._first_odom_time = None
        self._last_odom_time = None
        self._prev_odom_time = None
        self._prev_x = None
        self._prev_y = None
        self._odom_samples = 0
        self._path_length_m = 0.0
        self._moving_time_sec = 0.0

        self._latest_cmd_linear = 0.0
        self._latest_cmd_angular = 0.0

        self._goal_reached = False
        self._goal_time_sec = None

        self._stuck_time_sec = 0.0
        self._stuck_events = 0
        self._stuck_active = False
        self._stuck_active_duration = 0.0

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', lambda msg: self._scan_cb(msg, '/scan'), qos)
        self.create_subscription(
            LaserScan, '/scan_world', lambda msg: self._scan_cb(msg, '/scan_world'), qos
        )
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 20)
        self.create_subscription(Bool, '/goal_reached', self._goal_cb, 10)
        self.create_subscription(Float32, '/control_loop_ms', self._loop_time_cb, 20)
        self.create_timer(5.0, self._heartbeat)

        self.get_logger().info(f'Run metrics logger writing to {self._output_path}')

    def _heartbeat(self):
        self.get_logger().info(
            f'Metrics logger active: scans={self._scan_count} odom_samples={self._odom_samples}'
        )

    def _scan_cb(self, msg: LaserScan, source: str):
        if self._active_scan_source is None:
            self._active_scan_source = source
            self.get_logger().info(f'Using scan source {source} for metrics')
        elif source != self._active_scan_source:
            return

        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if self._scan_count > 0 and stamp > 0.0:
            previous = getattr(self, '_prev_scan_stamp', None)
            if previous is not None and stamp > previous:
                self._scan_period_ms.add((stamp - previous) * 1000.0)
        self._prev_scan_stamp = stamp
        self._scan_count += 1

    def _cmd_cb(self, msg: Twist):
        self._latest_cmd_linear = float(msg.linear.x)
        self._latest_cmd_angular = float(msg.angular.z)

    def _goal_cb(self, msg: Bool):
        if msg.data and not self._goal_reached:
            self._goal_reached = True
            self._goal_time_sec = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info('Metrics logger received goal-reached event.')

    def _loop_time_cb(self, msg: Float32):
        self._compute_loop_ms.add(float(msg.data))

    def _odom_cb(self, msg: Odometry):
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        actual_linear = abs(float(msg.twist.twist.linear.x))
        actual_angular = abs(float(msg.twist.twist.angular.z))

        if self._first_odom_time is None:
            self._first_odom_time = stamp
            self._prev_odom_time = stamp
            self._prev_x = x
            self._prev_y = y
            self._last_odom_time = stamp
            self._odom_samples = 1
            return

        self._odom_samples += 1
        self._last_odom_time = stamp

        dt = stamp - self._prev_odom_time if self._prev_odom_time is not None else 0.0
        dx = x - self._prev_x if self._prev_x is not None else 0.0
        dy = y - self._prev_y if self._prev_y is not None else 0.0
        self._path_length_m += math.hypot(dx, dy)

        if dt > 0.0:
            if actual_linear > STUCK_ACTUAL_LINEAR_MAX or actual_angular > STUCK_ACTUAL_ANGULAR_MAX:
                self._moving_time_sec += dt

            commanded_motion = (
                abs(self._latest_cmd_linear) > STUCK_CMD_LINEAR_MIN
                or abs(self._latest_cmd_angular) > STUCK_CMD_ANGULAR_MIN
            )
            actual_still = (
                actual_linear < STUCK_ACTUAL_LINEAR_MAX
                and actual_angular < STUCK_ACTUAL_ANGULAR_MAX
            )
            stalled = commanded_motion and actual_still and not self._goal_reached

            if stalled:
                self._stuck_time_sec += dt
                self._stuck_active_duration += dt
                self._stuck_active = True
            elif self._stuck_active:
                if self._stuck_active_duration >= STUCK_EVENT_MIN_DURATION:
                    self._stuck_events += 1
                self._stuck_active = False
                self._stuck_active_duration = 0.0

        self._prev_odom_time = stamp
        self._prev_x = x
        self._prev_y = y

    def _summary(self):
        if self._stuck_active and self._stuck_active_duration >= STUCK_EVENT_MIN_DURATION:
            stuck_events = self._stuck_events + 1
        else:
            stuck_events = self._stuck_events

        end_time = self._goal_time_sec if self._goal_time_sec is not None else self._last_odom_time
        if self._first_odom_time is not None and end_time is not None and end_time >= self._first_odom_time:
            mission_time_sec = end_time - self._first_odom_time
        else:
            mission_time_sec = 0.0

        return {
            'goal_reached': self._goal_reached,
            'goal_time_sec': self._goal_time_sec,
            'mission_time_sec': mission_time_sec,
            'spawn_pose_world': {
                'x_m': self._spawn_x,
                'y_m': self._spawn_y,
                'theta_rad': self._spawn_theta,
            },
            'path_length_m': self._path_length_m,
            'average_speed_mps': (
                self._path_length_m / mission_time_sec if mission_time_sec > 0.0 else 0.0
            ),
            'moving_time_sec': self._moving_time_sec,
            'stuck_time_sec': self._stuck_time_sec,
            'stuck_events': stuck_events,
            'scan_source': self._active_scan_source,
            'scan_samples': self._scan_count,
            'odom_samples': self._odom_samples,
            'scan_period_ms': self._scan_period_ms.as_dict(),
            'control_compute_ms': self._compute_loop_ms.as_dict(),
        }

    def _write_summary(self):
        if self._wrote_summary:
            return
        self._output_path.write_text(json.dumps(self._summary(), indent=2), encoding='utf-8')
        self._wrote_summary = True

    def destroy_node(self):
        try:
            self._write_summary()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RunMetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.get_logger().info(f'Run metrics saved to {node._output_path}')
        except Exception:
            pass
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
