#!/usr/bin/env python3
"""Screenshots and animated GIFs of RViz on a virtual display, for reports and docs.

Run inside the container while ./sim.sh (and whatever RViz should show) runs:
  python3 scripts/rviz_capture.py CONFIG.rviz OUT.png|OUT.gif|OUT.webp [--size WxH] [--wait S]
        [--frames N] [--period S] [--fixed-frame FRAME] [--view X Y SCALE]

Starts Xvfb and RViz with CONFIG (software OpenGL, full screen without panels, so the 3D view
fills the picture), waits --wait seconds for the displays to fill, then saves one picture (.png), or
frames every --period seconds as an animation (.gif, .webp): N of them, or with --frames 0 until Ctrl-C / SIGTERM.
--view overrides a top-down view's centre and scale (pixels per metre).
"""
import argparse
import os
import signal
import subprocess
import tempfile
import time

import yaml
from PIL import Image, ImageGrab

DISPLAY = ':97'


def report_config(path, width, height, fixed_frame, view):
    config = yaml.safe_load(open(path))
    config['Panels'] = []  # no Displays or Views panel beside the 3D view
    config['Window Geometry'] = {'Width': width, 'Height': height, 'X': 0, 'Y': 0}
    manager = config['Visualization Manager']
    if fixed_frame:
        manager['Global Options']['Fixed Frame'] = fixed_frame
    if view:
        manager['Views']['Current'].update(X=view[0], Y=view[1], Scale=view[2])
    for display in manager['Displays']:  # image panels would dock beside the 3D view
        if display.get('Class') == 'rviz_default_plugins/Image':
            display['Enabled'] = display['Value'] = False
    with tempfile.NamedTemporaryFile('w', suffix='.rviz', delete=False) as out:
        yaml.safe_dump(config, out)
    return out.name


def save_animation(frames, out, period):
    """Animated GIF or WebP (WebP: far smaller for textured scenes; GitHub shows both)."""
    if out.endswith('.webp'):
        frames[0].save(out, save_all=True, append_images=frames[1:], duration=int(period * 1000),
                       loop=0, quality=60, method=4)
        return
    palette = frames[len(frames) // 2].quantize(colors=255, method=Image.Quantize.MEDIANCUT)
    images = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    images[0].save(out, save_all=True, append_images=images[1:], duration=int(period * 1000),
                   loop=0, optimize=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('config')
    p.add_argument('out')
    p.add_argument('--size', default='1200x800')
    p.add_argument('--wait', type=float, default=8.0)
    p.add_argument('--frames', type=int, default=1)
    p.add_argument('--period', type=float, default=1.0)
    p.add_argument('--fixed-frame')
    p.add_argument('--view', type=float, nargs=3, metavar=('X', 'Y', 'SCALE'))
    args = p.parse_args()
    width, height = (int(v) for v in args.size.split('x'))
    config = report_config(args.config, width, height, args.fixed_frame, args.view)

    env = dict(os.environ, DISPLAY=DISPLAY, LIBGL_ALWAYS_SOFTWARE='1',
               __GLX_VENDOR_LIBRARY_NAME='mesa', QT_QPA_PLATFORM='xcb')
    for key in ('__NV_PRIME_RENDER_OFFLOAD', 'NVIDIA_DRIVER_CAPABILITIES'):
        env.pop(key, None)
    xvfb = subprocess.Popen(['Xvfb', DISPLAY, '-screen', '0', f'{width}x{height}x24', '-nolisten',
                             'tcp'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    rviz = subprocess.Popen(['rviz2', '-d', config, '--fullscreen', '--ros-args', '-p', 'use_sim_time:=true'],
                            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    stop = {'now': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
    frames = []
    try:
        end = time.time() + args.wait
        while time.time() < end and not stop['now']:
            time.sleep(0.1)
        while not stop['now'] and (args.frames == 0 or len(frames) < args.frames):
            frames.append(ImageGrab.grab(xdisplay=DISPLAY).convert('RGB'))
            end = time.time() + args.period
            while time.time() < end and not stop['now']:
                time.sleep(0.05)
        if not frames:
            frames.append(ImageGrab.grab(xdisplay=DISPLAY).convert('RGB'))
        if args.out.endswith(('.gif', '.webp')):
            save_animation(frames, args.out, args.period)
        else:
            frames[-1].save(args.out)
        print(f'saved {args.out} ({len(frames)} frame{"s" * (len(frames) > 1)})', flush=True)
    finally:
        rviz.terminate()
        try:
            rviz.wait(10)
        except subprocess.TimeoutExpired:
            rviz.kill()
        xvfb.terminate()
        os.unlink(config)


if __name__ == '__main__':
    main()
