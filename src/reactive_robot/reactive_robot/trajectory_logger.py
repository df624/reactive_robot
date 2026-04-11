#!/usr/bin/env python3
"""
Log odometry to CSV for offline trajectory plots.

This node is intentionally separate from the controller so trajectory history is
used only for analysis and reporting, never for behaviour decisions.
"""

import csv
import math
import os
from datetime import datetime
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Convert a quaternion into planar yaw."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class TrajectoryLogger(Node):

    def __init__(self):
        super().__init__('trajectory_logger')

        self.declare_parameter('output_csv', '')
        self.declare_parameter('sample_stride', 1)
        self.declare_parameter('flush_every', 10)

        output_csv = self.get_parameter('output_csv').value
        sample_stride = int(self.get_parameter('sample_stride').value)
        flush_every = int(self.get_parameter('flush_every').value)

        self._sample_stride = max(1, sample_stride)
        self._flush_every = max(1, flush_every)
        self._messages_seen = 0
        self._rows_written = 0

        if not output_csv:
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            output_csv = os.path.join(
                os.getcwd(), 'results', 'trajectories', f'trajectory_{stamp}.csv'
            )

        self._output_path = Path(output_csv).expanduser().resolve()
        self._output_path.parent.mkdir(parents=True, exist_ok=True)

        self._file = self._output_path.open('w', newline='', encoding='utf-8')
        self._writer = csv.writer(self._file)
        self._writer.writerow([
            'sim_time_sec',
            'x_m',
            'y_m',
            'yaw_rad',
            'linear_x_mps',
            'angular_z_rps',
        ])

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_timer(5.0, self._heartbeat)

        self.get_logger().info(
            f'Logging /odom to {self._output_path} (sample_stride={self._sample_stride})'
        )

    def _heartbeat(self):
        self.get_logger().info(
            f'Trajectory logger active: {self._rows_written} samples written'
        )

    def _odom_cb(self, msg: Odometry):
        self._messages_seen += 1
        if (self._messages_seen - 1) % self._sample_stride != 0:
            return

        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        twist = msg.twist.twist
        yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)

        self._writer.writerow([
            f'{stamp:.6f}',
            f'{pos.x:.6f}',
            f'{pos.y:.6f}',
            f'{yaw:.6f}',
            f'{twist.linear.x:.6f}',
            f'{twist.angular.z:.6f}',
        ])
        self._rows_written += 1

        if self._rows_written % self._flush_every == 0:
            self._file.flush()

    def destroy_node(self):
        try:
            self._file.flush()
            self._file.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.get_logger().info(f'Trajectory CSV saved to {node._output_path}')
        except Exception:
            pass
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
