#!/usr/bin/env python3
"""Top-down figure of leg odometry against FAST-LIO2 odometry over one run, on the floor map.

    python3 odometry_map.py <run folder> <floor folder>

Both tracks are dead reckoning: each is started at the map pose the localizer gave at the first
Nav2 goal and then follows only its own odometry, to the end of the last goal. Writes
<run folder>/odometry.png. Needs ROS (rosbag2_py) and the SDK on PYTHONPATH, as stations_map.py.
"""
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'bin'))
sys.path.insert(0, HERE)
from report import between, load_run, path_length, relative   # noqa: E402
from stations_map import MARGIN_M, read_map                     # noqa: E402

TRACKS = (('/lio_odom', 'FAST-LIO2 odometry', '#1F4E79'), ('/leg_odom2', 'leg odometry', '#C0504D'))


def start_pose(run, t0):
    """The map pose at t0: /odom_fused there, through the newest accepted map -> odom."""
    o = run['/odom_fused']
    x, y, yaw = o[np.searchsorted(o[:, 0], t0), 1:]
    f = run['cloud_fix']
    f = f[~np.isnan(f[:, 2]) & (f[:, 0] <= t0)][-1]
    c, s = math.cos(f[4]), math.sin(f[4])
    return f[2] + c * x - s * y, f[3] + s * x + c * y, f[4] + yaw


def placed(track, pose):
    """A track from its own first pose, laid down at pose (x, y, yaw) on the map."""
    r = relative(track)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.column_stack([pose[0] + c * r[:, 1] - s * r[:, 2], pose[1] + s * r[:, 1] + c * r[:, 2]])


def main(folder, floor):
    run = load_run(folder)
    t0, t1 = run['goals'][0]['start'], run['goals'][-1]['end']
    pose = start_pose(run, t0)
    g, res, ox, oy = read_map(floor)

    tracks = [(name, label, col, placed(between(run[name], t0, t1), pose)) for name, label, col in TRACKS]
    pts = np.vstack([t[3] for t in tracks])
    x0, y0 = pts.min(axis=0) - MARGIN_M
    x1, y1 = pts.max(axis=0) + MARGIN_M
    c0, c1 = max(int((x0 - ox) / res), 0), min(int((x1 - ox) / res), g.shape[1])
    r0, r1 = max(int((y0 - oy) / res), 0), min(int((y1 - oy) / res), g.shape[0])
    crop = g[r0:r1, c0:c1]
    img = np.full(crop.shape, 0.82)
    img[crop > 250] = 1.0
    img[crop < 100] = 0.1
    ext = [ox + c0 * res, ox + c1 * res, oy + r0 * res, oy + r1 * res]

    fig, ax = plt.subplots(figsize=(7, 7 * crop.shape[0] / crop.shape[1] + 0.4))
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower', extent=ext, interpolation='nearest')
    for name, label, col, xy in tracks:
        gap = math.hypot(*(xy[-1] - xy[0]))
        ax.plot(xy[:, 0], xy[:, 1], color=col, lw=1.2, label='%s, ends %.2f m from its start' % (label, gap))
        ax.plot(xy[-1, 0], xy[-1, 1], 'o', color=col, ms=5)
        print('%-20s %6.1f m walked, ends %.2f m from its start' % (label, path_length(xy), gap))
    ax.plot(pose[0], pose[1], 's', color='black', ms=8, label='start and end (station A)')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal')
    ax.legend(loc='best', fontsize=8, framealpha=0.9)
    fig.tight_layout()
    out = os.path.join(folder, 'odometry.png')
    fig.savefig(out, dpi=250, bbox_inches='tight')
    print('wrote', out)


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
