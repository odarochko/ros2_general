#!/usr/bin/env python3
"""Republish wheel odometry with a covariance, for robot_localization.

Gazebo's DiffDrive publishes /odom with an all-zero covariance, which the EKF would read as a
perfect sensor and let it overrule the camera, lidar and IMU. This copies the input to the
output with a fixed twist covariance (the twist_variance parameter).

  wheel_odom_covariance.py --ros-args -r input:=/odom -r output:=/localization/source/wheels
"""
import signal

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class WheelOdomCovariance(Node):
    def __init__(self):
        super().__init__('wheel_odom_covariance')
        # Variances of vx, vy, vz, vroll, vpitch, vyaw in (m/s)^2 and (rad/s)^2: wheels measure
        # speed well, and turn rate less well (wheel slip, most of all on skid-steer robots).
        variance = self.declare_parameter('twist_variance', [0.0025, 0.0025, 1e6, 1e6, 1e6, 0.01]).value
        self.covariance = [0.0] * 36
        for i, v in enumerate(variance):
            self.covariance[i * 7] = float(v)
        self.pub = self.create_publisher(Odometry, 'output', 10)
        self.create_subscription(Odometry, 'input', self.republish, 10)

    def republish(self, msg):
        msg.twist.covariance = self.covariance
        self.pub.publish(msg)


def main():
    # Ctrl-C as a plain KeyboardInterrupt: rclpy's own handler can shut down mid-callback and crash.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WheelOdomCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # launch forwards a second Ctrl-C: finish cleanly
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
