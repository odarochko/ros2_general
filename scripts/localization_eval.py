#!/usr/bin/env python3
"""Score localization modes against Gazebo's ground truth, and publish their paths for RViz.

Each estimate /localization/<mode>/odom starts at zero where the robot was when it started, so
the ground truth (/ground_truth/odom) is taken relative to that same moment. Every `period`
seconds the node logs, per mode, the position and heading error and the error as a percentage
of the distance driven since then.

Publishes, in the odom frame: /localization/<mode>/path and /localization/ground_truth/path.

  localization_eval.py --ros-args -p modes:="[wheels, lidar_wheels]" -p use_sim_time:=true
"""
import math
import signal

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def pose2d(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def relative(origin, pose):
    """pose expressed in the frame of origin (both x, y, yaw)."""
    ox, oy, oyaw = origin
    dx, dy = pose[0] - ox, pose[1] - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    return c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - oyaw)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PathRecorder:
    """A nav_msgs/Path that grows by one pose every 2 cm of travel."""

    def __init__(self, node, topic):
        self.pub = node.create_publisher(Path, topic, 1)
        self.path = Path()
        self.path.header.frame_id = 'odom'

    def add(self, stamp, x, y, yaw):
        poses = self.path.poses
        if poses and math.hypot(x - poses[-1].pose.position.x, y - poses[-1].pose.position.y) < 0.02:
            return
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = 'odom', stamp
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        poses.append(p)
        self.path.header.stamp = stamp

    def publish(self):
        self.pub.publish(self.path)


class Mode:
    def __init__(self, node, name):
        self.name = name
        self.origin = None      # ground truth when the first estimate arrived
        self.estimate = None
        self.distance = 0.0     # driven since then (ground truth)
        self.last_truth = None
        self.path = PathRecorder(node, f'/localization/{name}/path')


class LocalizationEval(Node):
    def __init__(self):
        super().__init__('localization_eval')
        names = self.declare_parameter('modes', ['wheels']).value
        period = self.declare_parameter('period', 5.0).value
        self.truth = None
        self.truth_origin = None
        self.truth_path = PathRecorder(self, '/localization/ground_truth/path')
        self.modes = [Mode(self, n) for n in names]
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        for mode in self.modes:
            self.create_subscription(Odometry, f'/localization/{mode.name}/odom',
                                     lambda msg, m=mode: self.on_estimate(m, msg), 10)
        self.create_timer(0.5, self.publish_paths)
        self.create_timer(period, self.report)

    def on_truth(self, msg):
        self.truth = pose2d(msg)
        for mode in self.modes:
            if mode.origin is not None:
                if mode.last_truth is not None:
                    mode.distance += math.dist(mode.last_truth[:2], self.truth[:2])
                mode.last_truth = self.truth
        if self.truth_origin is not None:
            self.truth_path.add(msg.header.stamp, *relative(self.truth_origin, self.truth))

    def on_estimate(self, mode, msg):
        if self.truth is None:
            return
        if mode.origin is None:
            mode.origin = mode.last_truth = self.truth
            if self.truth_origin is None:
                self.truth_origin = self.truth
        mode.estimate = pose2d(msg)
        mode.path.add(msg.header.stamp, *mode.estimate)

    def publish_paths(self):
        self.truth_path.publish()
        for mode in self.modes:
            mode.path.publish()

    def report(self):
        rows = []
        for mode in self.modes:
            if mode.estimate is None or self.truth is None:
                rows.append(f'  {mode.name:26s} waiting for /localization/{mode.name}/odom')
                continue
            tx, ty, tyaw = relative(mode.origin, self.truth)
            ex, ey, eyaw = mode.estimate
            pos = math.hypot(ex - tx, ey - ty)
            yaw = math.degrees(abs(wrap(eyaw - tyaw)))
            drift = f'{100 * pos / mode.distance:6.1f} %' if mode.distance > 0.5 else '      -'
            rows.append(f'  {mode.name:26s} {pos:8.3f} m {yaw:7.2f} deg {drift}  ({mode.distance:.1f} m driven)')
        self.get_logger().info('error vs ground truth:  position    heading   of distance\n' + '\n'.join(rows))


def main():
    # Ctrl-C as a plain KeyboardInterrupt: rclpy's own handler can shut down mid-callback and crash.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LocalizationEval()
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
