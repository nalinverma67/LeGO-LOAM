"""Make a lidar-only ROS 1 bag (and the matching ground truth) from a KITTI raw drive.

Replaces kitti2bag + rosbag filter: it reads the Velodyne .bin scans directly, so no
images are copied, no ROS is needed and the pandas/numpy version clash cannot happen.
Runs anywhere `pip install rosbags numpy` works (e.g. a python:3.12-slim container).

The drive can be given three ways:
  - an extracted folder           .../2011_10_03/2011_10_03_drive_0027_sync
  - the downloaded zip            .../2011_10_03_drive_0027_sync.zip
  - the zip's download URL        https://.../2011_10_03_drive_0027_sync.zip
With a URL, only the velodyne_points entries are fetched (HTTP range requests), so the
camera images (about half of a drive zip) are never downloaded and nothing but the bag
is written to disk. Seq 00: 8.8 GB fetched instead of 18.3 GB.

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
  python kitti_to_bag.py <drive> <out.bag> --seq 00 [--poses 00.txt --gt gt_00.tum]
  python kitti_to_bag.py <drive> <out.bag> --first 0 --last 1100
"""
import argparse
import struct
import time
import urllib.request
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor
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
ap.add_argument('drive', help='drive folder, drive zip, or the zip\'s https URL')
ap.add_argument('dst', type=Path)
ap.add_argument('--seq', choices=sorted(SEQUENCES), help='odometry sequence number')
ap.add_argument('--first', type=int)
ap.add_argument('--last', type=int)
ap.add_argument('--poses', type=Path, help='odometry ground-truth poses file (NN.txt)')
ap.add_argument('--gt', type=Path, help='TUM file to write the ground truth to')
ap.add_argument('--topic', default='/velodyne_points')
args = ap.parse_args()


def http_range(url, start, end, tries=5):
    """Bytes start..end (inclusive) of url, retrying transient network errors."""
    for k in range(tries):
        try:
            req = urllib.request.Request(url, headers={'Range': f'bytes={start}-{end}'})
            with urllib.request.urlopen(req, timeout=60) as r:
                if r.status != 206:
                    raise SystemExit(f'{url}: server ignored the Range header (HTTP {r.status})')
                data = r.read()
            if len(data) == end - start + 1:
                return data
        except (OSError, urllib.error.URLError) as e:
            err = e
        else:
            err = f'short read ({len(data)} of {end - start + 1} bytes)'
        time.sleep(2 ** k)
    raise SystemExit(f'{url}: range {start}-{end} failed after {tries} tries: {err}')


class HttpFile:
    """Just enough of a seekable file for zipfile to read the central directory."""

    def __init__(self, url):
        self.url, self.pos = url, 0
        with urllib.request.urlopen(urllib.request.Request(url, method='HEAD'), timeout=60) as r:
            self.size = int(r.headers['Content-Length'])

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, off, whence=0):
        self.pos = (off, self.pos + off, self.size + off)[whence]
        return self.pos

    def read(self, n=-1):
        end = self.size if n is None or n < 0 else min(self.pos + n, self.size)
        if end <= self.pos:
            return b''
        data = http_range(self.url, self.pos, end - 1)
        self.pos = end
        return data


class Drive:
    """Read files of a KITTI raw drive from a folder, a local zip or a zip URL."""

    def __init__(self, src):
        self.url = src if src.startswith(('http://', 'https://')) else None
        path = Path(src)
        if self.url or path.suffix == '.zip':
            self.zip = zipfile.ZipFile(HttpFile(self.url) if self.url else path)
            tops = {n.split('/')[1] for n in self.zip.namelist() if n.count('/') >= 2}
            if len(tops) != 1:
                raise SystemExit(f'{src}: expected one drive folder in the zip, found {sorted(tops)}')
            self.name = tops.pop()
            self.prefix = f'{self.name[:10]}/{self.name}/'
        else:
            if not path.is_dir():
                raise SystemExit(f'{src}: not a folder, .zip or URL')
            self.zip, self.name, self.root = None, path.name, path

    def read(self, rel):
        if self.zip is None:
            return (self.root / rel).read_bytes()
        info = self.zip.getinfo(self.prefix + rel)
        if not self.url:
            return self.zip.read(info)
        # One request per file: local header (30 bytes + name + extra) followed by the data.
        head = 30 + len(info.filename.encode()) + 1024
        raw = http_range(self.url, info.header_offset, info.header_offset + head + info.compress_size - 1)
        n_name, n_extra = struct.unpack('<HH', raw[26:30])
        data = raw[30 + n_name + n_extra:30 + n_name + n_extra + info.compress_size]
        if info.compress_type == zipfile.ZIP_DEFLATED:
            data = zlib.decompress(data, -15)
        elif info.compress_type != zipfile.ZIP_STORED:
            raise SystemExit(f'{info.filename}: unsupported zip compression {info.compress_type}')
        if zlib.crc32(data) != info.CRC:
            raise SystemExit(f'{info.filename}: CRC mismatch, download corrupted')
        return data


src = Drive(args.drive)
if args.seq:
    drive, first, last = SEQUENCES[args.seq]
    if drive not in src.name:
        raise SystemExit(f'sequence {args.seq} is {drive}, but the drive is {src.name}')
else:
    if args.first is None or args.last is None:
        raise SystemExit('give --seq, or both --first and --last')
    first, last = args.first, args.last
if args.dst.exists():
    raise SystemExit(f'{args.dst} already exists; delete it first')
if bool(args.poses) != bool(args.gt):
    raise SystemExit('give --poses and --gt together')


def parse_stamp(line):
    """'2011-09-30 12:40:47.390116680' -> ns since epoch (KITTI gives nanoseconds)."""
    day, frac = line.strip().split('.')
    sec = datetime.strptime(day, '%Y-%m-%d %H:%M:%S').replace(tzinfo=timezone.utc).timestamp()
    return int(sec) * 1_000_000_000 + int(frac.ljust(9, '0')[:9])


stamps = [parse_stamp(s) for s in src.read('velodyne_points/timestamps.txt').decode().splitlines() if s.strip()]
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



def scans():
    """Yield (frame, raw .bin bytes) in order; over a URL, keep a few requests in flight."""
    def get(i):
        return src.read(f'velodyne_points/data/{i:010d}.bin')
    if not src.url:
        yield from ((i, get(i)) for i in frames)
        return
    with ThreadPoolExecutor(8) as pool:
        window = []
        for i in frames:
            window.append((i, pool.submit(get, i)))
            if len(window) >= 16:
                j, fut = window.pop(0)
                yield j, fut.result()
        for j, fut in window:
            yield j, fut.result()


for a, b in zip(frames[:-1], frames[1:]):
    if stamps[b] <= stamps[a]:
        raise SystemExit(f'timestamps not increasing at frame {b}')

n_pts = 0
with Writer(args.dst) as writer:
    conn = writer.add_connection(args.topic, Cloud.__msgtype__, typestore=ts)
    for seq, (i, raw) in enumerate(scans()):
        t = stamps[i]
        pts = np.frombuffer(raw, dtype='<f4')  # x y z reflectance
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
