import json, sys, numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
D = sys.argv[1]
def pgm(f):
    b = open(f, 'rb').read(); parts = b.split(b'\n', 3)
    w, h = map(int, parts[1].split()); return np.frombuffer(parts[3], np.uint8)[:w*h].reshape(h, w)
g = pgm(D + '/map.pgm')[::-1]          # row 0 = lowest y
res, ox, oy = 0.1, -154.05, -101.05
occ = g < 100; free = g > 250
p = np.load(D + '/gravity_aligned_path.npy')
# the map's walls and free floor within 12 m of the path walked (stray cells far off are noise)
px, py = ((p[:, 0] - ox) / res).astype(int), ((p[:, 1] - oy) / res).astype(int)
m = 120
x0, x1 = max(px.min() - m, 0), min(px.max() + m, g.shape[1] - 1)
y0, y1 = max(py.min() - m, 0), min(py.max() + m, g.shape[0] - 1)
ys, xs = np.nonzero((occ | free)[y0:y1, x0:x1])
print('map extent %.0f x %.0f m' % (np.ptp(xs) * res, np.ptp(ys) * res), 'free cells', free.sum(), 'occ', occ.sum()); print('path', p.shape, 'length %.0f m' % np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum(),
      'z range %.1f..%.1f' % (p[:, 2].min(), p[:, 2].max()))
img = np.full(g.shape, 0.82); img[free] = 1.0; img[occ] = 0.1
pad = 0
ext = [ox + (x0 - pad) * res, ox + (x1 + pad) * res, oy + (y0 - pad) * res, oy + (y1 + pad) * res]
crop = img[y0 - pad:y1 + pad, x0 - pad:x1 + pad]
fig, ax = plt.subplots(figsize=(8, 8 * crop.shape[0] / crop.shape[1] + 0.3))
ax.imshow(crop, cmap='gray', vmin=0, vmax=1, origin='lower', extent=ext, interpolation='nearest')
ax.plot(p[:, 0], p[:, 1], color='#C0504D', lw=1.2, label='path walked while mapping')
ax.plot(p[0, 0], p[0, 1], 'o', color='#1F4E79', ms=7, label='start (the lab)')
ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_aspect('equal'); ax.legend(loc='lower right', fontsize=9, framealpha=0.9)
fig.tight_layout(); fig.savefig(D + '/uia-floor.png', dpi=250)
# 3D view of the cloud
raw = np.fromfile(D + '/gravity_aligned.ply', np.uint8)
hdr = raw.tobytes().index(b'end_header\n') + len('end_header\n')
pts = np.frombuffer(raw[hdr:].tobytes(), np.float32).reshape(-1, 4)[:, :3]
pts = pts[np.random.default_rng(0).choice(len(pts), 200000, replace=False)]
z = pts[:, 2]; lo, hi = np.percentile(z, [1, 99]); keep = (z > lo) & (z < hi); pts = pts[keep]
fig = plt.figure(figsize=(8, 5)); ax = fig.add_subplot(projection='3d')
ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=pts[:, 2], cmap='viridis', s=0.15, linewidths=0)
ax.plot(p[:, 0], p[:, 1], p[:, 2], color='#C0504D', lw=1.0)
ax.view_init(elev=38, azim=-60)
r = np.ptp(pts[:, :2], axis=0); ax.set_box_aspect((r[0], r[1], max(np.ptp(pts[:, 2]) * 3, 1)))
ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_zticks([])
fig.tight_layout(); fig.savefig(D + '/uia-3d.png', dpi=250)
print('cloud points', len(raw), 'height span %.1f m' % (hi - lo))
