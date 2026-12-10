#!/usr/bin/env python3
"""Figures, tables and a README for an experiment recorded by scripts/experiment.py.

  python3 scripts/make_report.py OUT_DIR

Reads OUT_DIR/experiment.txt and OUT_DIR/data/*.csv (true and estimated poses; SLAM runs also
their saved map), writes OUT_DIR/README.md and OUT_DIR/figures/*.png.

Errors are the estimate's distance from the true pose at the same moment. Localization
estimates start at zero where the robot was, so each is first moved onto the true start pose;
SLAM maps are in the world frame already (the robot starts at the origin). Map accuracy compares
the occupied cells of a SLAM map with the obstacles of the world's layout (models/generate.py):
the share of occupied cells within 10 cm of a real surface.
"""
import argparse
import csv
import importlib.util
import math
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, LogNorm  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402
from PIL import Image  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
MODES = ['camera', 'camera_imu', 'lidar', 'wheels', 'camera_wheels', 'lidar_wheels',
         'camera_lidar_wheels', 'camera_imu_lidar_wheels']
SLAM_METHODS = ['lidar', 'camera', 'camera_lidar', 'orbslam3', 'dpvo']

# Colours (the dataviz reference palette): one series colour against a grey truth.
TEXT, TEXT_2, GRID = '#191919', '#666666', '#e4e4e4'
ESTIMATE, TRUTH, OBSTACLE = '#257de0', '#666666', '#c9c9c9'
BLUES = LinearSegmentedColormap.from_list('blues', ['#cce3fd', '#84b9f3', '#338ced', '#1b64be',
                                                    '#0e3d7e'])
plt.rcParams.update({
    'font.size': 9, 'text.color': TEXT, 'axes.labelcolor': TEXT_2, 'axes.edgecolor': GRID,
    'xtick.color': TEXT_2, 'ytick.color': TEXT_2, 'axes.titlesize': 10, 'axes.titlecolor': TEXT,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'figure.dpi': 110,
    'savefig.bbox': 'tight', 'savefig.facecolor': 'white', 'legend.frameon': False})


# --- data ---------------------------------------------------------------------------------

def load_csv(path):
    rows = defaultdict(list)
    with open(path) as f:
        for r in csv.DictReader(f):
            rows[r['label']].append((float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
    return {label: np.array(sorted(v)) for label, v in rows.items()}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def truth_at(truth, t):
    yaw = np.interp(t, truth[:, 0], np.unwrap(truth[:, 3]))
    return np.stack([np.interp(t, truth[:, 0], truth[:, 1]),
                     np.interp(t, truth[:, 0], truth[:, 2]), wrap(yaw)], axis=-1)


def align_start(est, truth):
    """Move an estimate that starts at zero onto the true pose at its first sample."""
    g = truth_at(truth, est[0, 0])
    d = g[2] - est[0, 3]
    c, s = math.cos(d), math.sin(d)
    dx, dy = est[:, 1] - est[0, 1], est[:, 2] - est[0, 2]
    out = est.copy()
    out[:, 1] = g[0] + c * dx - s * dy
    out[:, 2] = g[1] + s * dx + c * dy
    out[:, 3] = wrap(est[:, 3] + d)
    return out


def errors(est, truth):
    """Per estimate sample: time, position error (m), heading error (deg)."""
    inside = (est[:, 0] >= truth[0, 0]) & (est[:, 0] <= truth[-1, 0])
    est = est[inside]
    g = truth_at(truth, est[:, 0])
    pos = np.hypot(est[:, 1] - g[:, 0], est[:, 2] - g[:, 1])
    head = np.degrees(np.abs(wrap(est[:, 3] - g[:, 2])))
    return est[:, 0] - truth[0, 0], pos, head


def stats(t, pos, head):
    return {'mean': pos.mean(), 'rmse': math.sqrt((pos ** 2).mean()), 'max': pos.max(),
            'final': pos[-1], 'heading_max': head.max(), 'heading_final': head[-1]}


def path_length(truth):
    return float(np.hypot(np.diff(truth[:, 1]), np.diff(truth[:, 2])).sum())


# --- the world ----------------------------------------------------------------------------

def world_layout(world):
    spec = importlib.util.spec_from_file_location('generate', ROOT / 'models' / 'generate.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.MODELS[world][0] if world in module.MODELS else None


def draw_world(ax, layout):
    for _, shape, x, y, yaw, size, _ in layout or []:
        if shape == 'box':
            hx, hy = size[0] / 2, size[1] / 2
            c, s = math.cos(yaw), math.sin(yaw)
            corners = [(x + c * px - s * py, y + s * px + c * py)
                       for px, py in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
            ax.add_patch(Polygon(corners, closed=True, fc=OBSTACLE, ec='none', zorder=0))
        else:
            ax.add_patch(Circle((x, y), size[0], fc=OBSTACLE, ec='none', zorder=0))


def surface_distance(points, layout):
    """Distance from each point to the nearest obstacle surface in the layout."""
    best = np.full(len(points), np.inf)
    for _, shape, x, y, yaw, size, _ in layout:
        p = points - (x, y)
        if shape == 'box':
            c, s = math.cos(-yaw), math.sin(-yaw)
            q = np.abs(np.stack([c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]], 1))
            d = q - (size[0] / 2, size[1] / 2)
            signed = np.hypot(*np.maximum(d, 0).T) + np.minimum(d.max(1), 0)
            best = np.minimum(best, np.abs(signed))
        else:
            best = np.minimum(best, np.abs(np.hypot(*p.T) - size[0]))
    return best


def load_map(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    image = np.array(Image.open(yaml_path.parent / meta['image']).convert('L'))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = image.shape
    return image, res, (ox, ox + w * res, oy, oy + h * res)


def map_accuracy(yaml_path, layout):
    image, res, (x0, _, _, y1) = load_map(yaml_path)
    rows, cols = np.nonzero(image < 50)  # occupied (black) cells
    known = int((image != 205).sum())    # 205: unknown
    out = {'area': known * res * res}
    if layout and len(rows):
        cells = np.stack([x0 + (cols + 0.5) * res, y1 - (rows + 0.5) * res], 1)
        d = surface_distance(cells, layout)
        out.update(within=float((d <= 0.10).mean()), mean_distance=float(d.mean()))
    return out


# --- figures ------------------------------------------------------------------------------

def frame_axes(ax, layout, truth):
    ax.set_aspect('equal')
    if layout:
        xs = [x for _, _, x, *_ in layout]
        ys = [y for _, _, _, y, *_ in layout]
        ax.set_xlim(min(xs) - 0.5, max(xs) + 0.5)
        ax.set_ylim(min(ys) - 0.5, max(ys) + 0.5)
    else:
        ax.set_xlim(truth[:, 1].min() - 1, truth[:, 1].max() + 1)
        ax.set_ylim(truth[:, 2].min() - 1, truth[:, 2].max() + 1)
    ax.tick_params(labelsize=7)
    ax.grid(False)


def paths_figure(path, panels, truth, layout, maps=None):
    """Small multiples: one panel per estimate, true path in grey, estimate in blue."""
    n = len(panels)
    cols = min(4, n)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(3.4 * cols, 2.9 * rows), squeeze=False)
    for ax in axes.flat[n:]:
        ax.set_visible(False)
    for ax, (name, est, subtitle) in zip(axes.flat, panels):
        if maps and maps.get(name):
            image, _, extent = load_map(maps[name])
            shown = np.where(image < 50, 70, np.where(image == 205, 238, 255)).astype(np.uint8)
            ax.imshow(shown, cmap='gray', vmin=0, vmax=255, extent=extent, origin='upper',
                      interpolation='nearest', zorder=0)
        else:
            draw_world(ax, layout)
        ax.plot(truth[:, 1], truth[:, 2], color=TRUTH, lw=1.6, label='true path', zorder=2)
        ax.plot(est[:, 1], est[:, 2], color=ESTIMATE, lw=1.3, label='estimate', zorder=3)
        frame_axes(ax, layout, truth)
        ax.set_title(f'{name}\n{subtitle}', fontsize=9, loc='left')
    axes.flat[0].legend(loc='upper left', bbox_to_anchor=(0, -0.08), ncol=2, fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def error_figure(path, series, ylabel='position error (m)'):
    """Small multiples of error over time, one shared y scale."""
    n = len(series)
    cols = min(4, n)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(3.4 * cols, 2.0 * rows), squeeze=False,
                             sharex=True, sharey=True)
    for ax in axes.flat[n:]:
        ax.set_visible(False)
    for ax, (name, t, err) in zip(axes.flat, series):
        ax.plot(t, err, color=ESTIMATE, lw=1.3)
        ax.set_title(name, fontsize=9, loc='left')
    # Only after every series is drawn: a limit set earlier stops autoscaling, freezing the
    # shared scale at the first panel's range and cutting the larger errors off.
    axes[0, 0].set_ylim(0, 1.05 * max((float(np.max(e)) for _, _, e in series if len(e)),
                                      default=1.0))
    for ax in axes[:, 0]:
        ax.set_ylabel(ylabel)
    for ax in axes[-1, :]:
        ax.set_xlabel('time (s)')
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def heatmap(path, robots, names, values, title, unit, fmt):
    """Robots x methods, one sequential blue scale (log: errors span decades)."""
    v = np.array([[values.get((r, n), np.nan) for n in names] for r in robots], float)
    fig, ax = plt.subplots(figsize=(1.0 + 1.25 * len(names), 0.8 + 0.5 * len(robots)))
    finite = v[np.isfinite(v)]
    norm = LogNorm(vmin=max(finite.min(), 1e-3), vmax=max(finite.max(), 2e-3)) if unit == 'm' \
        else None
    ax.imshow(np.ma.masked_invalid(v), cmap=BLUES, norm=norm, aspect='auto')
    ax.set_xticks(range(len(names)), [n.replace('_', ' ') for n in names], rotation=30,
                  ha='right')
    ax.set_yticks(range(len(robots)), robots)
    ax.grid(False)
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    for i in range(len(robots)):
        for j in range(len(names)):
            if np.isfinite(v[i, j]):
                level = norm(v[i, j]) if norm else (v[i, j] - finite.min()) / (np.ptp(finite) or 1)
                ax.text(j, i, fmt(v[i, j]), ha='center', va='center', fontsize=8,
                        color='white' if level > 0.55 else TEXT)
    ax.set_title(title, loc='left')
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# --- report -------------------------------------------------------------------------------

def table(header, rows):
    lines = ['| ' + ' | '.join(header) + ' |',
             '|' + '|'.join('---' if i == 0 else '---:' for i in range(len(header))) + '|']
    return '\n'.join(lines + ['| ' + ' | '.join(r) + ' |' for r in rows])


def media_section(out, run):
    media = out / 'media'
    # <run>_gazebo.webp, <run>_rviz.webp: one word after the run's name, so husky__camera does
    # not also take husky__camera_lidar's.
    found = [p for p in sorted(media.glob(f'{run}_*'))
             if p.suffix in ('.gif', '.png', '.webp') and '_' not in p.stem[len(run) + 1:]]
    if not found:
        return ''
    cells = ' '.join(f'<img src="media/{p.name}" width="49%">' for p in found)
    return f'<p>{cells}</p>\n\n'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('out', type=Path)
    args = p.parse_args()
    out = args.out.resolve()
    meta = dict(line.split(': ', 1) for line in (out / 'experiment.txt').read_text().splitlines())
    kind, world = meta['kind'], meta['world']
    robots = meta['robots'].split(',')
    figures = out / 'figures'
    figures.mkdir(exist_ok=True)
    layout = world_layout(world)
    md = []

    if kind == 'localization':
        md += [f'# Localization: eight sensor combinations in the {world} world', '',
               f'Robots: {", ".join(robots)}. Each robot drove the same {world} tour '
               '(`scripts/drive_tour.py`, steered by ground truth) once, with all eight modes '
               'of `launch/localization.launch.py` running side by side. Each estimate starts at '
               'zero; it is placed on the true start pose and compared with the true pose at '
               'every sample.', '']
        summary = {}
        for robot in robots:
            data = load_csv(out / 'data' / f'{robot}__localization.csv')
            truth = data['ground_truth']
            rows, panels, series = [], [], []
            for mode in MODES:
                if mode not in data:
                    continue
                est = align_start(data[mode], truth)
                t, pos, head = errors(est, truth)
                s = stats(t, pos, head)
                summary[(robot, mode)] = s['mean']
                rows.append([f'`{mode}`', f'{s["mean"]:.3f}', f'{s["rmse"]:.3f}',
                             f'{s["max"]:.3f}', f'{s["final"]:.3f}', f'{s["heading_final"]:.1f}'])
                panels.append((mode, est, f'mean error {s["mean"]:.2f} m'))
                series.append((mode, t, pos))
            paths_figure(figures / f'paths_{robot}.png', panels, truth, layout)
            error_figure(figures / f'error_{robot}.png', series)
            md += [f'## {robot}', '', f'Tour: {path_length(truth):.1f} m in '
                   f'{truth[-1, 0] - truth[0, 0]:.0f} s.', '', media_section(out, f'{robot}__localization'),
                   table(['mode', 'mean (m)', 'RMSE (m)', 'max (m)', 'final (m)',
                          'final heading (deg)'], rows), '',
                   f'![paths](figures/paths_{robot}.png)', '',
                   f'![error over time](figures/error_{robot}.png)', '']
        heatmap(figures / 'summary.png', robots, MODES, summary,
                'Mean position error (m), lower is better', 'm', lambda v: f'{v:.2f}')
        md[4:4] = ['![summary](figures/summary.png)', '']
    else:
        methods = [m for m in SLAM_METHODS if m in meta.get('methods', '').split(',')]
        md += [f'# SLAM in the {world} world', '',
               f'Robots: {", ".join(robots)}; methods: {", ".join(methods)}. Each run drove the '
               f'same {world} tour (`scripts/drive_tour.py`, steered by ground truth) with one '
               'SLAM method (`launch/slam.launch.py`). Pose error: the SLAM estimate '
               '(`map -> base_link`) against the true pose. Map accuracy: the share of the '
               "map's occupied cells within 10 cm of a real surface of the world.", '']
        pose, accuracy = {}, {}
        for robot in robots:
            rows, panels, series, maps = [], [], [], {}
            truth = None
            for method in methods:
                run = out / 'data' / f'{robot}__{method}'
                if not run.with_suffix('.csv').exists():
                    continue
                data = load_csv(run.with_suffix('.csv'))
                truth = data['ground_truth']
                t, pos, head = errors(data['slam'], truth) if 'slam' in data else (None, [], None)
                if not len(pos):  # no estimate during the tour (the method failed)
                    rows.append([f'`{method}`'] + ['no estimate'] + [''] * 5)
                    continue
                s = stats(t, pos, head)
                acc = map_accuracy(run.with_suffix('.yaml'), layout) \
                    if run.with_suffix('.yaml').exists() else {}
                pose[(robot, method)] = s['mean']
                if 'within' in acc:
                    accuracy[(robot, method)] = acc['within'] * 100
                maps[method] = run.with_suffix('.yaml') if acc else None
                rows.append([f'`{method}`', f'{s["mean"]:.3f}', f'{s["max"]:.3f}',
                             f'{s["final"]:.3f}', f'{s["heading_max"]:.1f}',
                             f'{acc["within"] * 100:.0f} %' if 'within' in acc else '-',
                             f'{acc["area"]:.0f}' if acc else '-'])
                subtitle = f'mean error {s["mean"]:.2f} m' + (
                    f', map {acc["within"] * 100:.0f} % accurate' if 'within' in acc else '')
                panels.append((method, data['slam'], subtitle))
                series.append((method, t, pos))
            if truth is None:
                continue
            paths_figure(figures / f'maps_{robot}.png', panels, truth, layout, maps)
            error_figure(figures / f'error_{robot}.png', series)
            md += [f'## {robot}', '', f'Tour: {path_length(truth):.1f} m in '
                   f'{truth[-1, 0] - truth[0, 0]:.0f} s.', '',
                   ''.join(media_section(out, f'{robot}__{m}') for m in methods),
                   table(['method', 'mean (m)', 'max (m)', 'final (m)', 'max heading (deg)',
                          'map accuracy', 'mapped area (m²)'], rows), '',
                   f'![maps and paths](figures/maps_{robot}.png)', '',
                   f'![error over time](figures/error_{robot}.png)', '']
        heatmap(figures / 'summary_pose.png', robots, methods, pose,
                'Mean pose error (m), lower is better', 'm', lambda v: f'{v:.3f}')
        extra = ['![summary: pose error](figures/summary_pose.png)', '']
        if accuracy:
            heatmap(figures / 'summary_map.png', robots, methods, accuracy,
                    'Map accuracy (% of occupied cells within 10 cm of a surface), higher is '
                    'better', '%', lambda v: f'{v:.0f}')
            extra += ['![summary: map accuracy](figures/summary_map.png)', '']
        md[4:4] = extra

    md += ['## Reproduce', '', '```bash',
           f'./report.sh {kind} {",".join(robots)} {world}'
           + (f' methods:={meta["methods"]}' if kind == 'slam' else ''), '```', '',
           'Results vary a little from run to run: the simulation runs in real time, so the '
           'estimators see slightly different timing each time.', '']
    (out / 'README.md').write_text('\n'.join(md))
    print(f'wrote {out / "README.md"}')


if __name__ == '__main__':
    main()
