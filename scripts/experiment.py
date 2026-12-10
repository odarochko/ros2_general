#!/usr/bin/env python3
"""Run a localization or SLAM experiment headless and record it, for scripts/make_report.py.

Run inside the container (./report.sh does this from the host):
  python3 scripts/experiment.py localization|slam OUT_DIR [--robots R,...] [--world W]
        [--methods M,...] [--speed M/S] [--media] [--keep]

For each robot (and, for slam, each method): starts Gazebo without a window, the robot in the
world, the estimators, scripts/record.py and scripts/drive_tour.py, and records the true and
estimated poses to OUT_DIR/data/<robot>__<method>.csv (localization: all modes in one run, as
<robot>__localization.csv). SLAM runs also save their map there. --media also films the run:
a Gazebo camera following the robot (scripts/gazebo_camera.py) and RViz
(scripts/rviz_capture.py), as animated WebP in OUT_DIR/media/; only the first robot's runs.

--keep adds the runs to an earlier experiment in OUT_DIR (same kind and world) instead of
starting a new one.

Runs in their own Gazebo partition and in a ROS domain that nothing else uses, so a ./sim.sh
running at the same time is not disturbed (and does not disturb the experiment).
"""
import argparse
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SLAM_METHODS = ['lidar', 'camera', 'camera_lidar']  # and orbslam3, dpvo, if asked for
NO_GRID = {'orbslam3', 'dpvo'}  # SLAM methods that build no occupancy grid: no map to save
MODES = ['camera', 'camera_imu', 'lidar', 'wheels', 'camera_wheels', 'lidar_wheels',
         'camera_lidar_wheels', 'camera_imu_lidar_wheels']
ENV = dict(os.environ, GZ_PARTITION=f'experiment_{os.getpid()}', PYTHONUNBUFFERED='1')


def free_domain():
    """A ROS domain with no nodes on it yet, so no other session's topics mix into the runs."""
    candidates = random.sample([d for d in range(30, 100) if d not in (77, 89)], 12)  # 77, 89: taken
    for domain in candidates:
        nodes = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'],
                               env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
                               capture_output=True, text=True, timeout=60).stdout
        if not nodes.strip():
            return domain
    raise SystemExit(f'no free ROS domain among {candidates}')


def start(cmd, log):
    """A process in its own process group, so stop() reaches everything it starts."""
    return subprocess.Popen(cmd, cwd=ROOT, env=ENV, stdout=open(log, 'w'),
                            stderr=subprocess.STDOUT, start_new_session=True)


def stop(proc, sig=signal.SIGINT, timeout=20):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def cleanup():
    """Kill anything left over in this experiment's Gazebo partition."""
    mine = f'GZ_PARTITION={ENV["GZ_PARTITION"]}'.encode()
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            if mine in open(f'/proc/{pid}/environ', 'rb').read().split(b'\0'):
                os.kill(int(pid), signal.SIGKILL)
        except (OSError, ProcessLookupError):
            pass


def run(name, robot, world, estimator, record_args, out, args, rviz_config=None, map_out=None):
    print(f'== {name}: {robot} in {world}', flush=True)
    logs = out / 'logs'
    logs.mkdir(parents=True, exist_ok=True)
    sim = start(['ros2', 'launch', 'launch/sim.launch.py', f'robot:={robot}', f'world:={world}',
                 'gz_args:=-s'], logs / f'{name}_sim.log')
    procs = []
    try:
        time.sleep(10)  # Gazebo up and the robot spawned
        procs.append(start(estimator, logs / f'{name}_estimator.log'))
        procs.append(start([sys.executable, 'scripts/record.py', str(out / 'data' / f'{name}.csv'),
                            *record_args], logs / f'{name}_record.log'))
        if args.media:
            media = out / 'media'
            media.mkdir(exist_ok=True)
            procs.append(start([sys.executable, 'scripts/gazebo_camera.py',
                                str(media / f'{name}_gazebo.webp'), '--follow', '-3.5', '-2.0',
                                '2.5', '--frames', '0', '--period', '2', '--size', '512x320',
                                '--fov', '1.2'], logs / f'{name}_gazebo_camera.log'))
            if rviz_config:
                procs.append(start([sys.executable, 'scripts/rviz_capture.py', rviz_config,
                                    str(media / f'{name}_rviz.webp'), '--frames', '0',
                                    '--period', '2', '--size', '800x560', '--wait', '5'],
                                   logs / f'{name}_rviz_capture.log'))
        tour = subprocess.run([sys.executable, 'scripts/drive_tour.py', '--speed',
                               str(args.speed), '--wait', '8'], cwd=ROOT, env=ENV,
                              capture_output=True, text=True, timeout=1200)
        print('  ' + (tour.stdout.strip().splitlines() or ['tour: no output'])[-1], flush=True)
        if tour.returncode:
            print(tour.stderr[-2000:], flush=True)
        time.sleep(3)
        if map_out:
            saver = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f',
                                    str(map_out), '--ros-args', '-p', 'use_sim_time:=true'],
                                   cwd=ROOT, env=ENV, capture_output=True, text=True, timeout=60)
            print('  map saved' if map_out.with_suffix('.yaml').exists()
                  else '  map NOT saved: ' + saver.stdout[-500:], flush=True)
    finally:
        for proc in reversed(procs):  # captures and recorder first: they save on the way out
            stop(proc, signal.SIGINT, timeout=60)
        stop(sim)
        cleanup()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('kind', choices=['localization', 'slam'])
    p.add_argument('out', type=Path)
    p.add_argument('--robots', default='husky')
    p.add_argument('--world', default='hall')
    p.add_argument('--methods', default=','.join(SLAM_METHODS), help='slam methods to run')
    p.add_argument('--speed', type=float, default=0.4)
    p.add_argument('--media', action='store_true', help='film the runs (GIFs, PNGs)')
    p.add_argument('--keep', action='store_true', help='add to an earlier experiment in OUT_DIR')
    args = p.parse_args()
    out = args.out.resolve()
    (out / 'data').mkdir(parents=True, exist_ok=True)
    robots_all, methods_all = args.robots.split(','), args.methods.split(',')
    if args.keep and (out / 'experiment.txt').exists():
        old = dict(line.split(': ', 1) for line in (out / 'experiment.txt').read_text().splitlines())
        if (old['kind'], old['world']) != (args.kind, args.world):
            raise SystemExit(f'{out} holds a {old["kind"]} experiment in {old["world"]}')
        robots_all = old['robots'].split(',') + [r for r in robots_all if r not in old['robots'].split(',')]
        if 'methods' in old:
            methods_all = old['methods'].split(',') + [m for m in methods_all
                                                       if m not in old['methods'].split(',')]
    ENV['ROS_DOMAIN_ID'] = str(free_domain())
    print(f'ROS domain {ENV["ROS_DOMAIN_ID"]}, Gazebo partition {ENV["GZ_PARTITION"]}', flush=True)

    robots = args.robots.split(',')
    for robot in robots:
        speed = min(args.speed, 0.25) if robot == 'turtlebot3' else args.speed
        args_robot = argparse.Namespace(**{**vars(args), 'speed': speed,
                                           'media': args.media and robot == robots[0]})
        if args.kind == 'localization':
            run(f'{robot}__localization', robot, args.world,
                ['ros2', 'launch', 'launch/localization.launch.py', 'rviz:=false', 'eval:=false'],
                [a for m in MODES for a in ('--odom', f'{m}=/localization/{m}/odom')],
                out, args_robot, rviz_config=str(ROOT / 'config' / 'localization.rviz'))
        else:
            for method in args.methods.split(','):
                name = f'{robot}__{method}'
                run(name, robot, args.world,
                    ['ros2', 'launch', 'launch/slam.launch.py', f'method:={method}', 'rviz:=false'],
                    ['--tf', 'slam=map:base_link'], out, args_robot,
                    rviz_config=str(ROOT / 'config' / 'slam.rviz'),
                    map_out=None if method in NO_GRID else out / 'data' / name)
    (out / 'experiment.txt').write_text(
        f'kind: {args.kind}\nworld: {args.world}\nrobots: {",".join(robots_all)}\n'
        + (f'methods: {",".join(methods_all)}\n' if args.kind == 'slam' else '')
        + f'speed: {args.speed}\n')


if __name__ == '__main__':
    main()
