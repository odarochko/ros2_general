#!/usr/bin/env python3
"""Pictures and animated GIFs of the running Gazebo world, for reports and docs.

Run inside the container while ./sim.sh runs (with or without the Gazebo window):
  python3 scripts/gazebo_camera.py OUT.png|OUT.gif|OUT.webp [--eye X Y Z] [--at X Y Z | --top]
        [--fov RAD] [--size WxH] [--frames N] [--period S] [--follow DX DY DZ]

Spawns a camera into the world (a static model named report_camera), bridges its image to ROS,
saves one picture (.png) or N frames as an animated GIF (.gif or .webp; --frames 0: until Ctrl-C or
SIGTERM), then removes the camera.
  --eye/--at   camera position and the point it looks at (default: a 3/4 view of the origin)
  --top        straight down from --eye, x to the right and y up, like a map
  --follow     keep the camera at this offset from the robot (its /ground_truth/odom pose,
               the offset turning with the robot) and look at the robot
"""
import argparse
import math
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

NAME = 'report_camera'
TOPIC = f'/{NAME}/image'


def camera_sdf(fov, width, height, rate):
    return f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{NAME}">
    <static>true</static>
    <link name="link">
      <sensor name="camera" type="camera">
        <always_on>1</always_on>
        <update_rate>{rate}</update_rate>
        <topic>{TOPIC}</topic>
        <camera>
          <horizontal_fov>{fov}</horizontal_fov>
          <image><width>{width}</width><height>{height}</height></image>
          <clip><near>0.05</near><far>200</far></clip>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>'''


def look_at(eye, at):
    """Roll, pitch, yaw that point a camera (looking along +x) from eye to at."""
    dx, dy, dz = (a - e for a, e in zip(at, eye))
    return 0.0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx)


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def world_name():
    out = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True, timeout=30).stdout
    return next(line.split('/')[2] for line in out.splitlines() if line.startswith('/world/'))


def gz_service(world, service, reqtype, req):
    subprocess.run(['gz', 'service', '-s', f'/world/{world}/{service}', '--reqtype', reqtype,
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                   capture_output=True, timeout=30)


def set_pose(world, xyz, rpy):
    x, y, z, w = quaternion(*rpy)
    gz_service(world, 'set_pose', 'gz.msgs.Pose',
               f'name: "{NAME}", position: {{x: {xyz[0]}, y: {xyz[1]}, z: {xyz[2]}}}, '
               f'orientation: {{x: {x}, y: {y}, z: {z}, w: {w}}}')


def to_pil(msg):
    channels = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    a = a[:, :msg.width * channels].reshape(msg.height, msg.width, channels)[:, :, :3]
    if msg.encoding.startswith('bgr'):
        a = a[:, :, ::-1]
    return PILImage.fromarray(np.ascontiguousarray(a))


def save_animation(frames, out, period):
    """Animated GIF or WebP (WebP: far smaller for textured scenes; GitHub shows both)."""
    if out.endswith('.webp'):
        frames[0].save(out, save_all=True, append_images=frames[1:], duration=int(period * 1000),
                       loop=0, quality=60, method=4)
        return
    palette = frames[len(frames) // 2].quantize(colors=255, method=PILImage.Quantize.MEDIANCUT)
    images = [f.quantize(palette=palette, dither=PILImage.Dither.NONE) for f in frames]
    images[0].save(out, save_all=True, append_images=images[1:], duration=int(period * 1000),
                   loop=0, optimize=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('out')
    p.add_argument('--eye', type=float, nargs=3, default=(-6.0, -8.0, 6.0))
    p.add_argument('--at', type=float, nargs=3, default=(0.0, 0.0, 0.0))
    p.add_argument('--top', action='store_true')
    p.add_argument('--follow', type=float, nargs=3, metavar=('DX', 'DY', 'DZ'))
    p.add_argument('--fov', type=float, default=1.0, help='horizontal field of view (rad)')
    p.add_argument('--size', default='1280x720')
    p.add_argument('--frames', type=int, default=1)
    p.add_argument('--period', type=float, default=0.5, help='seconds between GIF frames')
    args = p.parse_args()
    width, height = (int(v) for v in args.size.split('x'))
    animated = args.out.endswith(('.gif', '.webp'))
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)

    world = world_name()
    rpy = (0.0, math.pi / 2, math.pi / 2) if args.top else look_at(args.eye, args.at)
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', world, '-name', NAME,
                    '-string', camera_sdf(args.fov, width, height, max(2.0, 2 / args.period)),
                    '-x', str(args.eye[0]), '-y', str(args.eye[1]), '-z', str(args.eye[2]),
                    '-R', str(rpy[0]), '-P', str(rpy[1]), '-Y', str(rpy[2])],
                   check=True, capture_output=True, timeout=60)
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               f'{TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('gazebo_camera')
    state = {}
    stop = lambda *_: state.__setitem__('stop', True)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node.create_subscription(Image, TOPIC, lambda m: state.__setitem__('image', m), 1)
    node.create_subscription(Odometry, '/ground_truth/odom',
                             lambda m: state.__setitem__('robot', m.pose.pose), 1)
    frames = []
    try:
        deadline = time.time() + 60
        while 'image' not in state and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if 'image' not in state:
            raise SystemExit(f'no image on {TOPIC}: does the world load the Sensors system?')
        while not state.get('stop') and (args.frames == 0 or len(frames) < args.frames):
            if args.follow and 'robot' in state:
                pose = state['robot']
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                dx, dy, dz = args.follow
                at = (pose.position.x, pose.position.y, pose.position.z + 0.3)
                eye = (at[0] + dx * math.cos(yaw) - dy * math.sin(yaw),
                       at[1] + dx * math.sin(yaw) + dy * math.cos(yaw), at[2] + dz)
                set_pose(world, eye, look_at(eye, at))
            state.pop('image', None)
            end = time.time() + args.period
            while (time.time() < end or 'image' not in state) and not state.get('stop'):
                rclpy.spin_once(node, timeout_sec=0.05)  # wait for a frame rendered after the move
            if 'image' in state:
                frames.append(to_pil(state['image']))
        if animated:
            if not frames:
                raise SystemExit('no frames captured')
            save_animation(frames, args.out, args.period)
        else:
            frames[-1].save(args.out)
        print(f'saved {args.out} ({len(frames)} frame{"s" * (len(frames) > 1)}, {width}x{height})')
    finally:
        gz_service(world, 'remove', 'gz.msgs.Entity', f'name: "{NAME}", type: MODEL')
        bridge.terminate()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
