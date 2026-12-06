#!/usr/bin/env python3
"""Top-down figure of Nav2 walks on a floor map: one coloured path per goal.

    python3 stations_map.py <run folder> <floor folder> [A place] [B place]

<run folder> is a bin/run.py log (logs/<date>_<name>), <floor folder> holds map.pgm,
map.yaml and places.json (floors/<floor>, copied from ~/lite3_maps on perception).
Places default to `start` and `station`. Writes <run folder>/stations.png.
The path is /odom_fused put on the map with the newest map -> odom from /cloud_fix.
Needs ROS (rosbag2_py): source /opt/ros/jazzy/setup.bash first.
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'bin'))
from report import load_run   # noqa: E402

MARGIN_M = 3.0      # map shown around the walked paths
COLOURS = ['#C0504D', '#1F4E79', '#4F8A3C', '#8064A2', '#D08A1E', '#2E9C9C']


def read_map(floor):
    meta = dict(line.split(':', 1) for line in open(os.path.join(floor, 'map.yaml')) if ':' in line)
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip(' []\n').split(',')[:2]]
    b = open(os.path.join(floor, 'map.pgm'), 'rb').read()
    magic, size, _maxval, data = b.split(b'\n', 3)
    w, h = map(int, size.split())
    return np.frombuffer(data, np.uint8)[:w * h].reshape(h, w)[::-1], res, ox, oy   # row 0 = lowest y


def on_map(odom, fix):
    """odom rows (t, x, y, yaw) -> map rows (t, x, y), using the newest map -> odom at each time."""
    fix = fix[~np.isnan(fix[:, 2])]
    i = np.searchsorted(fix[:, 0], odom[:, 0], side='right') - 1
    keep = i >= 0
    odom, f = odom[keep], fix[i[keep]]
    c, s = np.cos(f[:, 4]), np.sin(f[:, 4])
    return np.column_stack([odom[:, 0], f[:, 2] + c * odom[:, 1] - s * odom[:, 2],
                            f[:, 3] + s * odom[:, 1] + c * odom[:, 2]])


def main(folder, floor, a_name='start', b_name='station'):
    run = load_run(folder)
    path = on_map(run['/odom_fused'], run['cloud_fix'])
    places = {p['name']: p for p in json.load(open(os.path.join(floor, 'places.json')))['places']}
    g, res, ox, oy = read_map(floor)

    walks = []
    for n, goal in enumerate(run['goals'], 1):
        end = goal['end'] if goal['end'] is not None else path[-1, 0]
        p = path[(path[:, 0] >= goal['start']) & (path[:, 0] <= end)]
        if len(p) > 1:
            walks.append((n, goal, end - goal['start'], p))
    if not walks:
        sys.exit('no Nav2 goals with a map pose in %s' % folder)

    pts = np.vstack([w[3][:, 1:] for w in walks] + [[[places[k]['x'], places[k]['y']]]
                                                     for k in (a_name, b_name) if k in places])
    x0, y0 = pts.min(axis=0) - MARGIN_M
    x1, y1 = pts.max(axis=0) + MARGIN_M
    c0, c1 = max(int((x0 - ox) / res), 0), min(int((x1 - ox) / res), g.shape[1])
    r0, r1 = max(int((y0 - oy) / res), 0), min(int((y1 - oy) / res), g.shape[0])
    crop = g[r0:r1, c0:c1]
    img = np.full(crop.shape, 0.82)     # unknown
    img[crop > 250] = 1.0               # free
    img[crop < 100] = 0.1               # wall
    ext = [ox + c0 * res, ox + c1 * res, oy + r0 * res, oy + r1 * res]

    fig, ax = plt.subplots(figsize=(7, 7 * crop.shape[0] / crop.shape[1] + 0.4))
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower', extent=ext, interpolation='nearest')
    ends = {label: (places[k]['x'], places[k]['y']) for k, label in ((a_name, 'A'), (b_name, 'B')) if k in places}

    def nearest(xy):
        return min(ends, key=lambda k: math.hypot(xy[0] - ends[k][0], xy[1] - ends[k][1])) if ends else '?'

    for (n, goal, dur, p), col in zip(walks, COLOURS * 3):
        ax.plot(p[:, 1], p[:, 2], color=col, lw=1.4, label='walk %d, %s to %s, %.0f s%s' % (
            n, nearest(p[0, 1:]), nearest(p[-1, 1:]), dur,
            '' if goal['result'] == 'succeeded' else ', ' + (goal['result'] or 'unfinished')))
    for k, label in ((a_name, 'A'), (b_name, 'B')):
        if k in places:
            x, y, yaw = places[k]['x'], places[k]['y'], math.radians(places[k]['yaw_deg'])
            ax.plot(x, y, 's', color='black', ms=8)
            ax.annotate('', (x + 0.8 * math.cos(yaw), y + 0.8 * math.sin(yaw)), (x, y),
                        arrowprops=dict(arrowstyle='->', color='black', lw=1.2))
            ax.annotate('station %s' % label, (x, y), (6, 6), textcoords='offset points', fontsize=10, weight='bold')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal')
    ax.legend(loc='best', fontsize=8, framealpha=0.9)
    fig.tight_layout()
    out = os.path.join(folder, 'stations.png')
    fig.savefig(out, dpi=250, bbox_inches='tight')
    for n, goal, dur, p in walks:
        walked = np.linalg.norm(np.diff(p[:, 1:], axis=0), axis=1).sum()
        print('walk %d  %-10s %5.1f s  %5.1f m on the map' % (n, goal['result'], dur, walked))
    print('wrote', out)


if __name__ == '__main__':
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
