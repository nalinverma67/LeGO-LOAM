"""Top-down LeGO-LOAM map coloured by elevation, like Fig. 10 of Shan & Englot (IROS 2018).

Reads the files mapOptimization writes on shutdown (upstream fileDirectory = /tmp/):
  finalCloud.pcd   global map (keyframes, downsampled), frame camera_init
  trajectory.pcd   keyframe positions AFTER loop-closure optimization (optional overlay)
Both are ASCII PCDs. camera_init axes: x left, y up, z forward, so the plot uses
-x (right) and z (forward) as the ground plane and y as elevation.

Usage:
  python plot_kitti_map.py <finalCloud.pcd> <out.png|pdf> [--traj trajectory.pcd] [--clip 2 98]
Needs numpy and matplotlib (e.g. a python:3.12-slim container, like the other scripts).
"""
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def read_ascii_pcd(path):
    with open(path, 'rb') as f:
        fields = None
        for line in f:
            line = line.decode('ascii', 'replace').strip()
            if line.startswith('FIELDS'):
                fields = line.split()[1:]
            elif line.startswith('DATA'):
                if line.split()[1] != 'ascii':
                    raise SystemExit(f'{path}: only ASCII PCDs are supported (got {line})')
                break
        if fields is None:
            raise SystemExit(f'{path}: no FIELDS line, not a PCD file?')
        data = np.loadtxt(f, dtype=np.float32, ndmin=2)
    return {name: data[:, i] for i, name in enumerate(fields)}


ap = argparse.ArgumentParser()
ap.add_argument('cloud', type=Path)
ap.add_argument('out', type=Path)
ap.add_argument('--traj', type=Path, help='trajectory.pcd to overlay')
ap.add_argument('--clip', type=float, nargs=2, default=(2, 98), metavar=('LO', 'HI'),
                help='elevation percentiles for the colour range (default 2 98)')
ap.add_argument('--size', type=float, default=0.5, help='marker size in points^2 (default 0.5)')
args = ap.parse_args()

m = read_ascii_pcd(args.cloud)
east, north, up = -m['x'], m['z'], m['y']
lo, hi = np.percentile(up, args.clip)
print(f'{len(up)} map points, elevation {up.min():.1f}..{up.max():.1f} m, colour range {lo:.1f}..{hi:.1f} m')

order = np.argsort(up)  # draw low points first so roofs/trees stay on top
fig, ax = plt.subplots(figsize=(10, 10), dpi=200)
sc = ax.scatter(east[order], north[order], c=up[order], s=args.size, cmap='jet',
                vmin=lo, vmax=hi, linewidths=0, rasterized=True)
fig.colorbar(sc, ax=ax, shrink=0.6, label='elevation (m, relative to start)')

if args.traj:
    t = read_ascii_pcd(args.traj)
    ax.plot(-t['x'], t['z'], color='white', lw=2.2)
    ax.plot(-t['x'], t['z'], color='black', lw=0.9, label=f'keyframes ({len(t["x"])}), loop-closed')
    ax.plot(-t['x'][0], t['z'][0], 'o', color='lime', mec='black', ms=7, label='start')
    ax.legend(loc='upper right')

ax.set_aspect('equal')
ax.set_xlabel('x (m)')
ax.set_ylabel('y (m)')
ax.set_title(f'LeGO-LOAM map: {args.cloud.parent.name or args.cloud.stem}')
fig.tight_layout()
fig.savefig(args.out)
print(f'wrote {args.out}')
