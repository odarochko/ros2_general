#!/usr/bin/env python3
"""Generate the hall model (model.sdf) and its textures (materials/textures/*.png).

A 20 x 14 m hall with walls, crates, pillars and barrels, all textured with random shapes, so
that camera odometry finds features everywhere and lidar odometry has structure to match.
Everything has collision. The middle (about x -1..4, y -1..3) is kept clear for test drives.

Edit LAYOUT or TEXTURES, then run:  python3 models/hall/generate.py
Pure Python (no numpy/PIL), deterministic: the same output every run.
"""
import random
import struct
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
WALL_H = 2.5

# (name, shape, x, y, yaw, size, texture); box size = (sx, sy, sz), cylinder size = (radius, length)
LAYOUT = [
    ('wall_north', 'box', 0, 7.1, 0, (20.4, 0.2, WALL_H), 'wall_a.png'),
    ('wall_south', 'box', 0, -7.1, 0, (20.4, 0.2, WALL_H), 'wall_b.png'),
    ('wall_east', 'box', 10.1, 0, 0, (0.2, 14.4, WALL_H), 'wall_b.png'),
    ('wall_west', 'box', -10.1, 0, 0, (0.2, 14.4, WALL_H), 'wall_a.png'),
    ('partition_west', 'box', -8, -1, 0, (0.2, 5, WALL_H), 'wall_b.png'),
    ('partition_east', 'box', 8.5, 3, 0, (3, 0.2, WALL_H), 'wall_a.png'),
    ('partition_south', 'box', 2, -6, 0, (0.2, 2, WALL_H), 'wall_a.png'),
    ('crate_1', 'box', 5.5, -1.5, 0.3, (1.0, 1.0, 1.2), 'crate.png'),
    ('crate_2', 'box', -4.5, 1, -0.2, (1.0, 1.0, 1.2), 'crate.png'),
    ('crate_3', 'box', 1.5, -4.5, 0.6, (1.0, 1.0, 1.2), 'crate.png'),
    ('crate_4', 'box', -2, 4.8, 0.1, (1.0, 1.0, 1.2), 'crate.png'),
    ('crate_5', 'box', 6.5, 4.5, -0.5, (1.4, 0.8, 1.2), 'crate.png'),
    ('crate_6', 'box', -7, -4.5, 0.4, (1.4, 0.8, 1.2), 'crate.png'),
    ('pillar_1', 'box', 4.8, 4.2, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
    ('pillar_2', 'box', -3.5, -3.5, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
    ('pillar_3', 'box', 7, -5, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
    ('pillar_4', 'box', -6.5, 4.5, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
    ('barrel_1', 'cylinder', 5.3, 1.6, 0, (0.3, 1.1), 'barrel.png'),
    ('barrel_2', 'cylinder', -1, -3.8, 0, (0.3, 1.1), 'barrel.png'),
    ('barrel_3', 'cylinder', -5.8, -1.2, 0, (0.3, 1.1), 'barrel.png'),
    ('barrel_4', 'cylinder', 0.5, 5.5, 0, (0.3, 1.1), 'barrel.png'),
]
FLOOR = (22, 16, 'floor.png')

# texture: (seed, background rgb, number of shapes, min size px, max size px); 1024 x 1024 each
TEXTURES = {
    'floor.png': (1, (105, 105, 100), 2500, 6, 40),
    'wall_a.png': (2, (180, 175, 160), 500, 15, 120),
    'wall_b.png': (3, (150, 165, 180), 500, 15, 120),
    'crate.png': (4, (150, 110, 70), 400, 10, 90),
    'pillar.png': (5, (200, 200, 200), 300, 10, 80),
    'barrel.png': (6, (60, 90, 140), 300, 10, 80),
}
TEXTURE_SIZE = 1024


def make_texture(seed, background, count, smin, smax, n=TEXTURE_SIZE):
    """Random rectangles and discs in random colours: lots of corners for feature detectors."""
    rnd = random.Random(seed)
    px = bytearray(bytes(background) * (n * n))
    for _ in range(count):
        colour = bytes(rnd.choice((rnd.randint(0, 70), rnd.randint(185, 255))) for _ in range(3))
        w, h = rnd.randint(smin, smax), rnd.randint(smin, smax)
        x0, y0 = rnd.randrange(n - w), rnd.randrange(n - h)
        disc = rnd.random() < 0.3
        for y in range(y0, y0 + h):
            if disc:  # ellipse inscribed in the w x h box
                dy = (y - y0 - h / 2 + 0.5) / (h / 2)
                half = int(w / 2 * max(0.0, 1 - dy * dy) ** 0.5)
                a, b = x0 + w // 2 - half, x0 + w // 2 + half
            else:
                a, b = x0, x0 + w
            px[(y * n + a) * 3:(y * n + b) * 3] = colour * (b - a)
    return png(n, n, px)


def png(w, h, rgb):
    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))
    rows = b''.join(b'\x00' + bytes(rgb[y * w * 3:(y + 1) * w * 3]) for y in range(h))
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(rows, 9)) + chunk(b'IEND', b''))


def material(texture):
    return (f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular><pbr><metal>'
            f'<albedo_map>materials/textures/{texture}</albedo_map>'
            f'<roughness>0.8</roughness><metalness>0</metalness></metal></pbr></material>')


def link(name, shape, x, y, yaw, size, texture):
    if shape == 'box':
        geometry, height = f'<box><size>{size[0]} {size[1]} {size[2]}</size></box>', size[2]
    else:
        geometry, height = f'<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>', size[1]
    return f'''    <link name="{name}">
      <pose>{x} {y} {height / 2} 0 0 {yaw}</pose>
      <collision name="collision"><geometry>{geometry}</geometry></collision>
      <visual name="visual"><geometry>{geometry}</geometry>{material(texture)}</visual>
    </link>'''


def model_sdf():
    fx, fy, ftex = FLOOR
    plane = f'<plane><normal>0 0 1</normal><size>{fx} {fy}</size></plane>'
    links = [f'''    <link name="floor">
      <collision name="collision"><geometry>{plane}</geometry></collision>
      <visual name="visual"><geometry>{plane}</geometry>{material(ftex)}</visual>
    </link>'''] + [link(*item) for item in LAYOUT]
    return ('<?xml version="1.0" ?>\n'
            '<!-- Generated by generate.py: edit LAYOUT there and re-run instead of editing this file. -->\n'
            '<sdf version="1.9">\n  <model name="hall">\n    <static>true</static>\n'
            + '\n'.join(links) + '\n  </model>\n</sdf>\n')


def main():
    textures = HERE / 'materials' / 'textures'
    textures.mkdir(parents=True, exist_ok=True)
    for name, params in TEXTURES.items():
        (textures / name).write_bytes(make_texture(*params))
    (HERE / 'model.sdf').write_text(model_sdf())
    print(f'wrote {HERE / "model.sdf"} and {len(TEXTURES)} textures in {textures}')


if __name__ == '__main__':
    main()
