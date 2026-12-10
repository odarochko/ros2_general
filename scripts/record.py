#!/usr/bin/env python3
"""Record the true and estimated robot poses of a run to CSV, for scripts/make_report.py.

Run inside the container while ./sim.sh and the estimators run; stop with Ctrl-C:
  python3 scripts/record.py OUT.csv [--odom LABEL=TOPIC ...] [--tf LABEL=PARENT:CHILD ...]
        [--rate HZ]

Rows: time (sim, s), label, x, y, yaw. Ground truth (/ground_truth/odom) is always recorded,
as ground_truth. --odom adds an odometry topic (e.g. wheels=/odom); --tf a transform looked up
at --rate (e.g. slam=map:base_link, the SLAM estimate of the robot's pose).
"""
import argparse
import csv
import math
import signal

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, path, odoms, tfs, rate):
        super().__init__('record', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.file = open(path, 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['t', 'label', 'x', 'y', 'yaw'])
        for label, topic in [('ground_truth', '/ground_truth/odom')] + odoms:
            self.create_subscription(Odometry, topic,
                                     lambda m, label=label: self.on_odom(label, m), 20)
        self.tfs, self.last = tfs, {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        if tfs:
            self.create_timer(1.0 / rate, self.on_timer)

    def write(self, t, label, x, y, yaw):
        self.csv.writerow([f'{t:.3f}', label, f'{x:.4f}', f'{y:.4f}', f'{yaw:.5f}'])

    def on_odom(self, label, msg):
        p = msg.pose.pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.write(t, label, p.position.x, p.position.y, yaw_of(p.orientation))

    def on_timer(self):
        for label, parent, child in self.tfs:
            try:
                tf = self.buffer.lookup_transform(parent, child, Time())
            except Exception:
                continue
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            if self.last.get(label) == stamp:
                continue
            self.last[label] = stamp
            tr = tf.transform.translation
            self.write(stamp, label, tr.x, tr.y, yaw_of(tf.transform.rotation))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('out')
    p.add_argument('--odom', action='append', default=[], metavar='LABEL=TOPIC')
    p.add_argument('--tf', action='append', default=[], metavar='LABEL=PARENT:CHILD')
    p.add_argument('--rate', type=float, default=10.0)
    args = p.parse_args()
    odoms = [tuple(o.split('=', 1)) for o in args.odom]
    tfs = [(label, *frames.split(':')) for label, frames in (t.split('=', 1) for t in args.tf)]

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder(args.out, odoms, tfs, args.rate)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
