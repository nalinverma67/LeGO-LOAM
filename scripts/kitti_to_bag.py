"""Make a lidar-only ROS 1 bag (and the matching ground truth) from a KITTI raw drive.

Replaces kitti2bag + rosbag filter: it reads the Velodyne .bin scans directly, so no
images are copied, no ROS is needed and the pandas/numpy version clash cannot happen.
Runs anywhere `pip install rosbags numpy` works (the Mac, or a python:3.12-slim container).

- Topic /velodyne_points (no remap needed), frame velodyne, fields x y z intensity
  (float32), one message per scan, header stamp = bag time = the scan's timestamp from
  velodyne_points/timestamps.txt. No ring field: build LeGO-LOAM with useCloudRing=false.
- Only the frames that belong to the odometry sequence are written (--seq picks them,
  e.g. seq 07 = 2011_09_30_drive_0027 frames 0..1100), so the bag and the ground truth
  cover exactly the same scans.
- With --poses (the odometry sequence's poses file, e.g. dataset/poses/07.txt) it also
  writes the ground truth as a TUM file, stamped with the same scan times, so evo can
  match it against LeGO-LOAM's output. Poses are KITTI's: left camera (cam0) frame,
  x right, y down, z forward. eval_kitti.sh handles the axis difference to LeGO-LOAM.

Usage:
  python kitti_to_bag.py <drive_sync_dir> <out.bag> --seq 07 [--poses 07.txt --gt gt_07.tum]
  python kitti_to_bag.py <drive_sync_dir> <out.bag> --first 0 --last 1100
"""
import argparse
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

# KITTI odometry sequence -> (raw drive, first frame, last frame), from the odometry devkit
SEQUENCES = {
    '00': ('2011_10_03_drive_0027', 0, 4540), '01': ('2011_10_03_drive_0042', 0, 1100),
    '02': ('2011_10_03_drive_0034', 0, 4660), '04': ('2011_09_30_drive_0016', 0, 270),
    '05': ('2011_09_30_drive_0018', 0, 2760), '06': ('2011_09_30_drive_0020', 0, 1100),
    '07': ('2011_09_30_drive_0027', 0, 1100), '08': ('2011_09_30_drive_0028', 1100, 5170),
    '09': ('2011_09_30_drive_0033', 0, 1590), '10': ('2011_09_30_drive_0034', 0, 1200),
}

ap = argparse.ArgumentParser()
ap.add_argument('drive', type=Path, help='e.g. .../2011_09_30/2011_09_30_drive_0027_sync')
ap.add_argument('dst', type=Path)
ap.add_argument('--seq', choices=sorted(SEQUENCES), help='odometry sequence number')
ap.add_argument('--first', type=int)
ap.add_argument('--last', type=int)
ap.add_argument('--poses', type=Path, help='odometry ground-truth poses file (NN.txt)')
ap.add_argument('--gt', type=Path, help='TUM file to write the ground truth to')
ap.add_argument('--topic', default='/velodyne_points')
args = ap.parse_args()

if args.seq:
    drive, first, last = SEQUENCES[args.seq]
    if drive not in args.drive.name:
        raise SystemExit(f'sequence {args.seq} is {drive}, but the folder is {args.drive.name}')
else:
    if args.first is None or args.last is None:
        raise SystemExit('give --seq, or both --first and --last')
    first, last = args.first, args.last
if args.dst.exists():
    raise SystemExit(f'{args.dst} already exists; delete it first')
if bool(args.poses) != bool(args.gt):
    raise SystemExit('give --poses and --gt together')

velo = args.drive / 'velodyne_points'


def parse_stamp(line):
    """'2011-09-30 12:40:47.390116680' -> ns since epoch (KITTI gives nanoseconds)."""
    day, frac = line.strip().split('.')
    sec = datetime.strptime(day, '%Y-%m-%d %H:%M:%S').replace(tzinfo=timezone.utc).timestamp()
    return int(sec) * 1_000_000_000 + int(frac.ljust(9, '0')[:9])


stamps = [parse_stamp(s) for s in (velo / 'timestamps.txt').read_text().splitlines() if s.strip()]
if last >= len(stamps):
    raise SystemExit(f'frame {last} requested but the drive has only {len(stamps)} scans')
frames = range(first, last + 1)

ts = get_typestore(Stores.ROS1_NOETIC)
Cloud = ts.types['sensor_msgs/msg/PointCloud2']
Header = ts.types['std_msgs/msg/Header']
Time = ts.types['builtin_interfaces/msg/Time']
PointField = ts.types['sensor_msgs/msg/PointField']
FIELDS = [PointField(name=n, offset=4 * i, datatype=7, count=1)
          for i, n in enumerate(('x', 'y', 'z', 'intensity'))]

prev, n_pts = None, 0
with Writer(args.dst) as writer:
    conn = writer.add_connection(args.topic, Cloud.__msgtype__, typestore=ts)
    for seq, i in enumerate(frames):
        t = stamps[i]
        if prev is not None and t <= prev:
            raise SystemExit(f'timestamps not increasing at frame {i}')
        prev = t
        pts = np.fromfile(velo / 'data' / f'{i:010d}.bin', dtype='<f4')  # x y z reflectance
        n = pts.size // 4
        n_pts += n
        msg = Cloud(
            header=Header(seq=seq, stamp=Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000),
                          frame_id='velodyne'),
            height=1, width=n, fields=FIELDS, is_bigendian=False, point_step=16,
            row_step=16 * n, data=pts.view(np.uint8), is_dense=True)
        writer.write(conn, t, ts.serialize_ros1(msg, Cloud.__msgtype__))
        if (seq + 1) % 200 == 0:
            print(f'{seq + 1}/{len(frames)} scans', flush=True)

print(f'done: {len(frames)} scans (frames {first}..{last}, avg {n_pts / len(frames):.0f} points), '
      f'{(stamps[last] - stamps[first]) / 1e9:.1f} s -> {args.dst}')


def rot_to_quat(R):
    """3x3 rotation -> (qx, qy, qz, qw)."""
    tr = np.trace(R)
    if tr > 0:
        s = 2 * np.sqrt(tr + 1)
        w, x, y, z = s / 4, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    else:
        k = int(np.argmax(np.diag(R)))
        i, j = (k + 1) % 3, (k + 2) % 3
        s = 2 * np.sqrt(1 + R[k, k] - R[i, i] - R[j, j])
        q = np.empty(3)
        q[k], q[i], q[j] = s / 4, (R[i, k] + R[k, i]) / s, (R[j, k] + R[k, j]) / s
        w = (R[j, i] - R[i, j]) / s
        x, y, z = q
    return x, y, z, w


if args.poses:
    poses = np.loadtxt(args.poses).reshape(-1, 3, 4)
    if len(poses) != len(frames):
        raise SystemExit(f'{args.poses} has {len(poses)} poses but {len(frames)} scans were written')
    with open(args.gt, 'w') as f:
        for k, P in enumerate(poses):
            t = stamps[first + k]
            x, y, z, w = rot_to_quat(P[:, :3])
            f.write(f'{t // 1_000_000_000}.{t % 1_000_000_000:09d} '
                    f'{P[0, 3]:.6f} {P[1, 3]:.6f} {P[2, 3]:.6f} {x:.9f} {y:.9f} {z:.9f} {w:.9f}\n')
    print(f'ground truth: {len(poses)} poses -> {args.gt}')
