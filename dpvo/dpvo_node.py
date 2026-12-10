#!/usr/bin/env python3
"""DPV-SLAM (github.com/princeton-vl/DPVO) as a ROS 2 node, a SLAM method for launch/slam.launch.py.

DPVO follows small patches through the camera images with a trained network and bundle adjustment
on the GPU; with loop_closure (DPV-SLAM) it also links new frames to old patches nearby and
optimizes the whole trajectory. Loop closure is off by default: on the hall tour, closing the loop
on the way back moved the live pose by more than it corrected (and tripped the odometry check
below). DPVO is monocular, so its trajectory has no scale, and its first estimates are poor: it
starts once the image moves enough, often on a turn, which shows little of the scene's depth. So
this node:

- keeps map -> odom as it is (the wheel odometry) until DPVO has run `settle` keyframes;
- then anchors DPVO at the last keyframe of its start, placing that camera where odometry had it;
- from then on publishes the robot's pose from DPVO's motion since that keyframe, scaled to metres
  by the depth image. DPVO's scale drifts along the way, so each step between keyframes gets its
  own: the median ratio of measured depth to DPVO's depth over its keyframes' patches (smoothed
  over neighbouring keyframes). DPVO's own rescaling of its map at loop closure is turned off.
- checks DPVO against the wheel odometry over the last 2 s: DPVO sometimes loses its heading on a
  turn on the spot. If they disagree by more than `check_heading` degrees, or `check_distance`
  metres plus 30 % of the distance driven, it restarts DPVO and goes back to map -> odom as it was
  2 s before, so the robot goes on with wheel odometry until DPVO has settled again.

Subscribes rgb/image (rgb8), depth/image (32FC1, metres) and rgb/camera_info. Publishes the
robot's pose as the map -> odom TF, like slam_toolbox and rtabmap: projected to 2D, the map frame
being the odom frame as it was at the start (the spawn pose). No occupancy grid. DPVO tracks every
`stride`-th image (DPVO's network is trained on more motion between images than 15 Hz gives a
slow robot; on the hall tour every 2nd or 3rd was 2-4 times more accurate than every one), and
skips images that arrive while it is busy.

Needs an NVIDIA GPU, and DPVO with PyTorch (dpvo/install.sh, in the image).
"""
import math
import threading
import traceback

import numpy as np
import rclpy
import torch
from geometry_msgs.msg import TransformStamped
from message_filters import Subscriber, TimeSynchronizer
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from scipy.ndimage import median_filter
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from dpvo.config import cfg
from dpvo.dpvo import DPVO

PREFIX = '/opt/dpvo'  # dpvo/install.sh
MIN_SAMPLES = 10      # patches with a measured depth a keyframe needs for its own scale
SMOOTH = 9            # keyframes a scale is smoothed over (median)
CHECK_SPAN = 2.0      # s of motion compared with odometry


def matrix(xyz, quat):
    """4x4 transform from a translation and an (x, y, z, w) quaternion."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quat).as_matrix()
    T[:3, 3] = xyz
    return T


def cameras(poses):
    """DPVO's poses, (n, 7): x y z qx qy qz qw from world to camera, as camera -> world 4x4s."""
    T = np.tile(np.eye(4), (len(poses), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(poses[:, 3:]).as_matrix()
    T[:, :3, 3] = poses[:, :3]
    return np.linalg.inv(T)


def tf_matrix(t):
    return matrix([t.translation.x, t.translation.y, t.translation.z],
                  [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])


def to_2d(T):
    """(x, y, yaw) of a 3D transform."""
    return np.array([T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])])


def from_2d(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = p[:2]
    return T


class DpvoSlam(Node):
    def __init__(self):
        super().__init__('dpvo')
        param = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        self.base_frame = param('base_frame', 'base_link')
        self.odom_frame = param('odom_frame', 'odom')
        self.map_frame = param('map_frame', 'map')
        self.network = param('network', f'{PREFIX}/models/dpvo.pth')
        self.depth_range = (param('min_depth', 0.3), param('max_depth', 8.0))  # trusted for scale
        self.settle = param('settle', 15)               # keyframes before DPVO is trusted
        self.check_heading = math.radians(param('check_heading', 10.0))
        self.check_distance = param('check_distance', 0.3)
        self.stride = param('stride', 2)                # track every stride-th image
        self.images = 0
        cfg.merge_from_file(f'{PREFIX}/DPVO/config/default.yaml')
        cfg.LOOP_CLOSURE = param('loop_closure', False)  # true: DPV-SLAM's loop closure
        cfg.BUFFER_SIZE = param('buffer_size', 8192)    # keyframes DPVO can hold

        self.slam = None
        self.intrinsics = None
        self.keyframes = {}      # DPVO frame -> (measured depth at its patches, odom pose)
        self.started = None      # keyframes DPVO had when it started tracking
        self.anchor = None       # (DPVO frame, its camera in the map)
        self.history = []        # (time, robot in the map by DPVO, by odometry) over CHECK_SPAN
        self.map_odom = np.zeros(3)
        self.latest = None       # the newest images, not yet tracked
        self.lock = threading.Lock()
        self.publish_lock = threading.Lock()
        self.wake = threading.Event()
        self.stopping = threading.Event()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(CameraInfo, 'rgb/camera_info', self.on_info, 1)
        self.sync = TimeSynchronizer([Subscriber(self, Image, 'rgb/image'),
                                      Subscriber(self, Image, 'depth/image')], 10)
        self.sync.registerCallback(self.on_images)
        # Keep map -> odom current between images, so TF lookups at the latest time succeed.
        self.create_timer(0.05, lambda: self.publish(self.get_clock().now()))
        self.thread = threading.Thread(target=self.worker)
        self.thread.start()

    def on_info(self, info):
        if self.intrinsics is None:
            k = info.k
            self.intrinsics = torch.tensor([k[0], k[4], k[2], k[5]], dtype=torch.float,
                                           device='cuda')

    def on_images(self, rgb, depth):
        self.images += 1
        if self.images % self.stride:
            return
        with self.lock:
            self.latest = (rgb, depth)
        self.wake.set()

    def worker(self):
        """DPVO in its own thread: tracking a frame can take longer than the camera's period."""
        while not self.stopping.is_set():
            if not self.wake.wait(1.0):
                continue
            self.wake.clear()
            with self.lock:
                frame, self.latest = self.latest, None
            if frame is None or self.intrinsics is None:
                continue
            try:
                with torch.no_grad():
                    self.track(*frame)
            except Exception:  # keep the node up; DPVO's errors are logged
                self.get_logger().error(traceback.format_exc(), throttle_duration_sec=10.0)

    def track(self, rgb, depth):
        if rgb.encoding not in ('rgb8', 'bgr8') or depth.encoding != '32FC1' or \
                (rgb.height, rgb.width) != (depth.height, depth.width):
            self.get_logger().error(f'need rgb8 or bgr8 and 32FC1 images of one size, got '
                                    f'{rgb.encoding} {rgb.width}x{rgb.height} and {depth.encoding} '
                                    f'{depth.width}x{depth.height}', throttle_duration_sec=10.0)
            return
        stamp = Time.from_msg(rgb.header.stamp)
        try:
            base_cam = tf_matrix(self.tf_buffer.lookup_transform(
                self.base_frame, rgb.header.frame_id, Time()).transform)
            odom_base = to_2d(tf_matrix(self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, stamp, Duration(seconds=0.1)).transform))
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return

        h, w = rgb.height - rgb.height % 16, rgb.width - rgb.width % 16  # DPVO's network needs this
        image = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.step)[:h, :w * 3]
        image = image.reshape(h, w, 3)
        if rgb.encoding == 'rgb8':
            image = image[..., ::-1]  # DPVO takes BGR, as OpenCV reads images
        image = torch.from_numpy(image.copy()).permute(2, 0, 1).cuda()
        # A patch centre (u, v) on DPVO's 1/4 resolution grid covers pixels 4u..4u+3.
        z = np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.step // 4)
        z = z[2:h:4, 2:w:4]

        if self.slam is None:
            self.slam = DPVO(cfg, self.network, ht=h, wd=w)
            self.slam.pg.normalize = lambda: None  # keep DPVO's units: the scales stay valid
            self.keyframes, self.started, self.anchor, self.history = {}, None, None, []
            self.get_logger().info(f'DPVO loaded ({self.network}), loop closure '
                                   f'{"on" if cfg.LOOP_CLOSURE else "off"}')
        frame = self.slam.counter  # this image's number in DPVO (its pg.tstamps_)
        self.slam(stamp.nanoseconds * 1e-9, image, self.intrinsics)
        pg, n = self.slam.pg, self.slam.n
        c = self.slam.P // 2
        if n > 0 and pg.tstamps_[n - 1] == frame:  # a new keyframe: its patches are fixed now
            uv = np.rint(pg.patches_[n - 1, :, :2, c, c].cpu().numpy()).astype(int)
            self.keyframes[frame] = (z[uv[:, 1], uv[:, 0]], odom_base)
        if not self.slam.is_initialized:
            return
        if self.started is None:
            self.started = n
            self.get_logger().info('DPVO started tracking')
        stamps = pg.tstamps_[:n]
        if self.anchor is None:
            if n < self.started + self.settle:
                return
            # The last keyframe of DPVO's start, at the pose odometry gave it: DPVO only ever
            # drops one of its last few keyframes, so this one stays.
            f = int(stamps[self.started - 1])
            with self.lock:
                map_base = from_2d(self.map_odom) @ from_2d(self.keyframes[f][1])
            self.anchor = (f, map_base @ base_cam)
            self.get_logger().info(f'anchored DPVO at its keyframe {self.started - 1}; '
                                   'publishing its pose')
        j = int(np.nonzero(stamps == self.anchor[0])[0][0])
        self.keyframes = {f: v for f, v in self.keyframes.items() if f in set(stamps[j:n].tolist())}
        scales = self.scales(j, n)
        if scales is None:
            self.get_logger().warn('no depth for the scale', throttle_duration_sec=5.0)
            return
        # Each step between keyframes since the anchor, scaled by its own keyframes; the newest
        # keyframe is this image (DPVO only drops one of its older ones).
        cams = cameras(pg.poses_[j:n].cpu().numpy().astype(float))
        to_anchor = np.linalg.inv(cams[0])
        steps = np.diff((to_anchor @ cams)[:, :3, 3], axis=0)
        anchor_cam = to_anchor @ cams[-1]
        anchor_cam[:3, 3] = (steps * ((scales[:-1] + scales[1:]) / 2)[:, None]).sum(0)
        map_base = to_2d(self.anchor[1] @ anchor_cam @ np.linalg.inv(base_cam))

        if self.lost(stamp.nanoseconds * 1e-9, map_base, odom_base):
            # Back to map -> odom from before the check's span (DPVO went wrong somewhere in it),
            # and restart DPVO on the next image.
            _, map0, odom0 = self.history[0]
            with self.lock:
                self.map_odom = to_2d(from_2d(map0) @ np.linalg.inv(from_2d(odom0)))
            self.slam = None
            torch.cuda.empty_cache()
            self.publish(stamp)
            return
        with self.lock:
            self.map_odom = to_2d(from_2d(map_base) @ np.linalg.inv(from_2d(odom_base)))
        self.get_logger().info(f'scale {scales[-1]:.3f} m per DPVO unit, {n} keyframes',
                               throttle_duration_sec=10.0)
        self.publish(stamp)

    def scales(self, lo, hi):
        """Metres per DPVO unit for keyframes lo..hi-1: the median of measured depth x DPVO's
        inverse depth over each one's patches, smoothed over its neighbours. The newest keyframe's
        depths are only a first guess, so it takes its neighbours'."""
        pg, c = self.slam.pg, self.slam.P // 2
        inverse = pg.patches_[lo:hi, :, 2, c, c].cpu().numpy()
        measured = np.stack([self.keyframes[f][0] for f in pg.tstamps_[lo:hi].tolist()])
        ok = np.isfinite(measured) & (measured > self.depth_range[0]) & \
            (measured < self.depth_range[1]) & (inverse > 0)
        ok[-1] = False
        enough = ok.sum(1) >= MIN_SAMPLES
        if not enough.any():
            return None
        ratio = np.where(ok, measured * inverse, np.nan)
        scales = np.full(hi - lo, np.nanmedian(ratio[enough]))
        scales[enough] = np.nanmedian(ratio[enough], axis=1)
        return median_filter(scales, size=SMOOTH, mode='nearest')

    def lost(self, t, map_base, odom_base):
        """Whether DPVO's motion over the last CHECK_SPAN s disagrees with the odometry's."""
        self.history = [h for h in self.history if h[0] > t - CHECK_SPAN] + [(t, map_base, odom_base)]
        t0, map0, odom0 = self.history[0]
        if t - t0 < 0.75 * CHECK_SPAN:
            return False
        # Each one's motion in its own frame, so an offset between the two does not count.
        by_dpvo = np.linalg.inv(from_2d(map0)) @ from_2d(map_base)
        by_odom = np.linalg.inv(from_2d(odom0)) @ from_2d(odom_base)
        heading = abs(to_2d(np.linalg.inv(by_odom) @ by_dpvo)[2])
        distance = np.linalg.norm(by_dpvo[:2, 3] - by_odom[:2, 3])
        if heading <= self.check_heading and \
                distance <= self.check_distance + 0.3 * np.linalg.norm(by_odom[:2, 3]):
            return False
        self.get_logger().warn(
            f'DPVO lost track: over {t - t0:.1f} s it turned {math.degrees(heading):.0f} deg and '
            f'moved {distance:.2f} m differently from the odometry. Restarting it; until it has '
            'settled, the robot goes on with wheel odometry.')
        return True

    def stop(self):
        """Let DPVO finish its image: the process aborts if it exits while CUDA is busy."""
        self.stopping.set()
        self.wake.set()
        self.thread.join()

    def publish(self, stamp):
        if not rclpy.ok():
            return
        with self.lock:
            x, y, yaw = self.map_odom
        tf = TransformStamped()
        tf.header.stamp = stamp.to_msg()
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        with self.publish_lock:
            self.tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = DpvoSlam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
