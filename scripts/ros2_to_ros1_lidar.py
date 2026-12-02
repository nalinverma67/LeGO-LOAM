"""Convert a ROS 2 bag (mcap/sqlite) of Ouster lidar data to a ROS 1 bag for LeGO-LOAM.

- Keeps only the PointCloud2 topic (default /ouster/points).
- Shifts every cloud's header stamp by one constant offset so it lines up with the
  bag's recording time. The Ouster was in internal-clock mode (header stamps count
  from sensor boot, ~2000 s), which doesn't match the /clock that
  `rosbag play --clock` publishes. A constant shift keeps the sensor's exact
  scan-to-scan timing.
- Replaces NaN points (no laser return) with 0,0,0 and sets is_dense = true.
  LeGO-LOAM's imageProjection shuts down on any cloud with is_dense = false, and it
  would misalign the ring field if NaNs were removed instead. Zero-range points are
  dropped by LeGO-LOAM's minimum-range filter, so the 128 x 1024 grid stays intact.
- Writes a BZ2-compressed ROS 1 bag by default. Not LZ4: the LZ4 that rosbags writes
  is rejected by ROS 1's roslz4 ("ROSLZ4_DATA_ERROR: malformed data to decompress").
  If disk space allows, `--compression none` plays fastest.

Usage: python ros2_to_ros1_lidar.py <ros2_bag_dir> <out.bag> [--topic /ouster/points] [--compression bz2|none] [--keep-stamps]
"""
import argparse
from pathlib import Path

import numpy as np

from rosbags.rosbag1 import Writer
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

ap = argparse.ArgumentParser()
ap.add_argument('src', type=Path)
ap.add_argument('dst', type=Path)
ap.add_argument('--topic', default='/ouster/points')
ap.add_argument('--compression', choices=['bz2', 'none'], default='bz2')
ap.add_argument('--keep-stamps', action='store_true', help='do not overwrite header stamps')
args = ap.parse_args()

ros2 = get_typestore(Stores.ROS2_HUMBLE)
ros1 = get_typestore(Stores.ROS1_NOETIC)
Time = ros1.types['builtin_interfaces/msg/Time']
MSGTYPE = 'sensor_msgs/msg/PointCloud2'

if args.dst.exists():
    raise SystemExit(f'{args.dst} already exists; delete it first')

n = 0
writer = Writer(args.dst)
if args.compression == 'bz2':
    writer.set_compression(Writer.CompressionFormat.BZ2)
with Reader(args.src) as reader, writer:
    conns = [c for c in reader.connections if c.topic == args.topic]
    if not conns:
        raise SystemExit(f'topic {args.topic} not found; topics: {sorted({c.topic for c in reader.connections})}')
    out = writer.add_connection(args.topic, MSGTYPE, typestore=ros1)
    first = None
    offset = 0
    for conn, t, raw in reader.messages(connections=conns):
        raw1 = ros2.cdr_to_ros1(raw, MSGTYPE)  # CDR -> ROS 1 wire format (adds Header.seq)
        msg = ros1.deserialize_ros1(raw1, MSGTYPE)
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if first is None:
            first = msg.header.stamp
            offset = t - stamp  # recording time - sensor time, from the first cloud
        if not args.keep_stamps:
            new = stamp + offset
            msg.header.stamp = Time(sec=new // 1_000_000_000, nanosec=new % 1_000_000_000)
        # zero out NaN points (x, y, z are float32 at the offsets the fields give)
        offs = {f.name: f.offset for f in msg.fields}
        pts = np.frombuffer(msg.data, dtype=np.uint8).copy().reshape(-1, msg.point_step)
        xyz = [pts[:, offs[k]:offs[k] + 4].view(np.float32) for k in ('x', 'y', 'z')]
        bad = np.isnan(xyz[0][:, 0]) | np.isnan(xyz[1][:, 0]) | np.isnan(xyz[2][:, 0])
        for a in xyz:
            a[bad] = 0.0
        msg.data = pts.reshape(-1)
        msg.is_dense = True
        raw1 = ros1.serialize_ros1(msg, MSGTYPE)
        writer.write(out, t, raw1)
        n += 1
        if n % 100 == 0:
            print(f'{n} clouds written', flush=True)

print(f'done: {n} clouds -> {args.dst}')
print(f'original first header stamp: {first.sec}.{first.nanosec:09d} s'
      + ('' if args.keep_stamps else f' (shifted by {offset / 1e9:.3f} s to recording time)'))
