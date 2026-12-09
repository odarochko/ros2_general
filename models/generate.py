#!/usr/bin/env python3
"""Generate the world models in models/: hall, office and warehouse (model.sdf, model.config
and materials/textures/*.png each), used by worlds/hall.sdf, office.sdf and warehouse.sdf.

Every surface is textured with random shapes, so camera odometry finds features everywhere, and
every obstacle is at least 1.1 m tall, so the robots' 2D lidars (0.3 to 1 m above the floor)
see it. Everything has collision. Robots spawn at the origin, which each layout keeps clear.
In hall and office every object has its own texture, so no two places look alike to a camera;
the warehouse's shelves all share one, as real ones do.

  hall       20 x 14 m: crates, pillars and barrels around a clear middle (about x -1..4, y -1..3)
  office     16 x 12 m: a 3 m corridor along x with five rooms off it, 2 m doorways, furniture
  warehouse  24 x 16 m: four rows of 2.2 m shelves, 3 m aisles; repetitive, hard for SLAM

Edit MODELS or TEXTURES, then run:  python3 models/generate.py
Pure Python (no numpy/PIL), deterministic: the same output every run.
"""
import random
import struct
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
WALL_H = 2.5


def walls(name, axis, at, start, end, texture, doors=(), width=2.0):
    """A 0.2 m wall along x (axis='x', at y=at) or y, from start to end, with doorways."""
    cuts = sorted((c - width / 2, c + width / 2) for c in doors)
    edges = [start] + [e for cut in cuts for e in cut] + [end]
    out = []
    for i, (a, b) in enumerate(zip(edges[::2], edges[1::2])):
        mid, length = (a + b) / 2, b - a
        x, y = (mid, at) if axis == 'x' else (at, mid)
        size = (length, 0.2, WALL_H) if axis == 'x' else (0.2, length, WALL_H)
        out.append((f'{name}_{i}', 'box', round(x, 3), round(y, 3), 0, size, texture))
    return out


# Layout items: (name, shape, x, y, yaw, size, texture); box size = (sx, sy, sz),
# cylinder size = (radius, length).
HALL = [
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

OFFICE = (
    walls('wall_north', 'x', 6.1, -8.2, 8.2, 'wall_a.png')
    + walls('wall_south', 'x', -6.1, -8.2, 8.2, 'wall_b.png')
    + walls('wall_east', 'y', 8.1, -6.0, 6.0, 'wall_b.png')
    + walls('wall_west', 'y', -8.1, -6.0, 6.0, 'wall_a.png')
    # the corridor, y -1.5..1.5, and its doorways into the rooms
    + walls('corridor_north', 'x', 1.6, -8.0, 8.0, 'wall_b.png', doors=(-5.0, 0.75, 5.75))
    + walls('corridor_south', 'x', -1.6, -8.0, 8.0, 'wall_a.png', doors=(-4.0, 4.0))
    # rooms: three north of the corridor, two south
    + walls('room_nw', 'y', -2.0, 1.7, 6.0, 'wall_a.png')
    + walls('room_ne', 'y', 3.5, 1.7, 6.0, 'wall_b.png')
    + walls('room_s', 'y', 0.0, -6.0, -1.7, 'wall_b.png')
    + [
        ('bookshelf_1', 'box', -7.6, 4.0, 0, (0.5, 2.0, 2.0), 'crate.png'),
        ('cabinet_1', 'box', -4.5, 4.4, 0, (1.0, 1.0, 1.2), 'pillar.png'),
        ('cabinet_2', 'box', 1.5, 4.6, 0, (1.4, 0.8, 1.2), 'crate.png'),
        ('pillar_1', 'box', -0.8, 3.4, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
        ('bookshelf_2', 'box', 6.0, 5.6, 0, (2.0, 0.5, 2.0), 'crate.png'),
        ('cabinet_3', 'box', 6.6, 3.0, 0.3, (1.0, 1.0, 1.2), 'pillar.png'),
        ('bookshelf_3', 'box', -7.6, -4.0, 0, (0.5, 2.0, 2.0), 'crate.png'),
        ('cabinet_4', 'box', -3.0, -4.5, -0.2, (1.0, 1.0, 1.2), 'pillar.png'),
        ('barrel_1', 'cylinder', -5.6, -3.0, 0, (0.3, 1.1), 'barrel.png'),
        ('barrel_2', 'cylinder', 2.0, -4.2, 0, (0.3, 1.1), 'barrel.png'),
        ('bookshelf_4', 'box', 5.5, -5.6, 0, (2.0, 0.5, 2.0), 'crate.png'),
        ('cabinet_5', 'box', 6.5, -3.0, 0, (1.0, 1.0, 1.2), 'pillar.png'),
    ]
)

WAREHOUSE = (
    walls('wall_north', 'x', 8.1, -12.2, 12.2, 'wall_a.png')
    + walls('wall_south', 'x', -8.1, -12.2, 12.2, 'wall_b.png')
    + walls('wall_east', 'y', 12.1, -8.0, 8.0, 'wall_b.png')
    + walls('wall_west', 'y', -12.1, -8.0, 8.0, 'wall_a.png')
    # shelf rows along x at y = +-2.4 and +-6.4, split by a 5 m cross aisle at x = 0
    + [(f'shelf_{"w" if x < 0 else "e"}{i}', 'box', x, y, 0, (7.5, 1.0, 2.2), 'shelf.png')
       for i, y in enumerate((-6.4, -2.4, 2.4, 6.4)) for x in (-6.25, 6.25)]
    + [
        ('pillar_1', 'box', 0, 4.4, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
        ('pillar_2', 'box', 0, -4.4, 0, (0.4, 0.4, WALL_H), 'pillar.png'),
        ('pallet_1', 'box', 11.0, 7.3, 0, (1.2, 1.0, 1.2), 'crate.png'),
        ('pallet_2', 'box', 11.0, -7.3, 0.2, (1.2, 1.0, 1.2), 'crate.png'),
        ('pallet_3', 'box', -11.0, -7.3, 0, (1.0, 1.2, 1.2), 'crate.png'),
        ('pallet_4', 'box', -6.0, 5.3, 0.1, (1.2, 1.0, 1.2), 'crate.png'),
        ('barrel_1', 'cylinder', 7.0, 1.3, 0, (0.3, 1.1), 'barrel.png'),
        ('barrel_2', 'cylinder', -6.0, -1.3, 0, (0.3, 1.1), 'barrel.png'),
        ('barrel_3', 'cylinder', 3.5, -5.4, 0, (0.3, 1.1), 'barrel.png'),
    ]
)

# name: (layout, floor (sx, sy, texture), unique textures per object, description)
MODELS = {
    'hall': (HALL, (22, 16, 'floor.png'), True,
             'Textured hall with walls, crates, pillars and barrels, for camera and lidar odometry.'),
    'office': (OFFICE, (17, 13, 'floor.png'), True,
               'Office: a corridor with five rooms off it, doorways and furniture.'),
    'warehouse': (WAREHOUSE, (25, 17, 'floor.png'), False,
                  'Warehouse: rows of shelves with aisles between them.'),
}

# texture style: (seed, background rgb, number of shapes, min size px, max size px);
# 1024 x 1024 each. With unique textures, each object gets its style with its own seed.
TEXTURES = {
    'floor.png': (1, (105, 105, 100), 2500, 6, 40),
    'wall_a.png': (2, (180, 175, 160), 500, 15, 120),
    'wall_b.png': (3, (150, 165, 180), 500, 15, 120),
    'crate.png': (4, (150, 110, 70), 400, 10, 90),
    'pillar.png': (5, (200, 200, 200), 300, 10, 80),
    'barrel.png': (6, (60, 90, 140), 300, 10, 80),
    'shelf.png': (7, (190, 120, 40), 450, 10, 100),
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


def model_sdf(name, layout, floor):
    fx, fy, ftex = floor
    plane = f'<plane><normal>0 0 1</normal><size>{fx} {fy}</size></plane>'
    links = [f'''    <link name="floor">
      <collision name="collision"><geometry>{plane}</geometry></collision>
      <visual name="visual"><geometry>{plane}</geometry>{material(ftex)}</visual>
    </link>'''] + [link(*item) for item in layout]
    return ('<?xml version="1.0" ?>\n'
            '<!-- Generated by models/generate.py: edit the layout there and re-run instead of '
            'editing this file. -->\n'
            f'<sdf version="1.9">\n  <model name="{name}">\n    <static>true</static>\n'
            + '\n'.join(links) + '\n  </model>\n</sdf>\n')


def model_config(name, description):
    return (f'<?xml version="1.0" ?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n'
            f'  <sdf version="1.9">model.sdf</sdf>\n'
            f'  <description>{description} Generated by models/generate.py.</description>\n'
            '</model>\n')


def main():
    for name, (layout, floor, unique, description) in MODELS.items():
        folder = HERE / name
        textures = folder / 'materials' / 'textures'
        if textures.exists():
            for old in textures.glob('*.png'):
                old.unlink()
        textures.mkdir(parents=True, exist_ok=True)
        files = {floor[2]: TEXTURES[floor[2]]}
        if unique:  # one texture per object: the style, with a seed of its own
            renamed = []
            for i, item in enumerate(layout):
                style = TEXTURES[item[-1]]
                files[f'{item[0]}.png'] = (style[0] * 1000 + i,) + style[1:]
                renamed.append(item[:-1] + (f'{item[0]}.png',))
            layout = renamed
        else:
            files.update((item[-1], TEXTURES[item[-1]]) for item in layout)
        for texture, style in files.items():
            (textures / texture).write_bytes(make_texture(*style))
        (folder / 'model.sdf').write_text(model_sdf(name, layout, floor))
        (folder / 'model.config').write_text(model_config(name, description))
        print(f'{name}: model.sdf, model.config and {len(files)} textures in {folder}')


if __name__ == '__main__':
    main()
