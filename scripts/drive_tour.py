#!/usr/bin/env python3
"""Drive the robot along a fixed tour of the world, for repeatable mapping and comparisons.

Run inside the container while ./sim.sh runs:
  python3 scripts/drive_tour.py [--world NAME] [--speed M/S] [--wait S]

Steers with Gazebo's true pose (/ground_truth/odom), not with any estimate, so every run drives
the same path whatever is being tested: SLAM, localization, or a map to save. The tours start
and end at the spawn pose (the origin) and fit Husky-sized robots; the 2 m simple_ugv fits the
hall tour only. Turns happen on the spot, between straight legs.
"""
import argparse
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

TOURS = {  # waypoints (x, y), in order
    'hall': [(3, 0), (3, -1.8), (-2.2, -1.8), (-2.2, 2.3), (3.3, 2.3), (3.3, 0), (0, 0)],
    # along the corridor, into each of the five rooms and back out
    'office': [(5.75, 0), (5.75, 3.0), (5.75, 0), (4, 0), (4, -3.5), (4, 0), (0.75, 0),
               (0.75, 3.3), (0.75, 0), (-4, 0), (-4, -3.3), (-4, 0), (-5, 0), (-5, 3.3),
               (-5, 0), (0, 0)],
    # the middle aisle east, the east end aisle north, back west along a shelf aisle, down the
    # cross aisle, the west half the same way
    'warehouse': [(11, 0), (11, 4.4), (1.2, 4.4), (1.2, 0), (-1.2, 0), (-1.2, -4.4),
                  (-11, -4.4), (-11, 0), (0, 0)],
    'simple': [(3, 0), (3, 2), (0, 2), (0, 0)],
}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def running_world():
    out = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True, timeout=30).stdout
    return next((line.split('/')[2] for line in out.splitlines() if line.startswith('/world/')),
                None)


class Tour(Node):
    def __init__(self):
        super().__init__('drive_tour')
        self.pose = None
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_pose, 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send(self, vx, wz):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        self.cmd.publish(t)

    def go_to(self, wx, wy, speed, timeout=300.0):
        start = time.time()
        while time.time() - start < timeout:
            x, y, yaw = self.pose
            distance = math.hypot(wx - x, wy - y)
            if distance < 0.1:
                break
            error = wrap(math.atan2(wy - y, wx - x) - yaw)
            if abs(error) > 0.15:  # turn on the spot first
                self.send(0.0, math.copysign(max(0.1, min(0.5, 1.5 * abs(error))), error))
            else:
                self.send(min(speed, 0.5 * distance + 0.05), 2.0 * error)
            self.spin_for(0.05)
        self.send(0.0, 0.0)
        self.spin_for(0.3)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--world', help='tour to drive (default: the running world)')
    p.add_argument('--speed', type=float, default=0.4, help='top speed, m/s (default 0.4)')
    p.add_argument('--wait', type=float, default=5.0,
                   help='seconds to wait after the robot appears, e.g. for SLAM to start')
    args = p.parse_args()
    world = args.world or running_world()
    if world not in TOURS:
        raise SystemExit(f'no tour for world {world!r}; tours: {", ".join(TOURS)}')

    rclpy.init()
    node = Tour()
    deadline = time.time() + 120
    while node.pose is None and time.time() < deadline:
        node.spin_for(0.2)
    if node.pose is None:
        raise SystemExit('no /ground_truth/odom: is ./sim.sh running?')
    node.spin_for(args.wait)
    start = time.time()
    for i, (wx, wy) in enumerate(TOURS[world]):
        node.go_to(wx, wy, args.speed)
        node.get_logger().info(f'waypoint {i + 1}/{len(TOURS[world])} ({wx}, {wy})')
    for _ in range(10):
        node.send(0.0, 0.0)
        node.spin_for(0.05)
    print(f'{world} tour done in {time.time() - start:.0f} s', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
