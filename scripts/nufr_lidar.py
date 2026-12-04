"""Join NUFR-M3F split ROS 1 bags into one small lidar-only bag for LeGO-LOAM.

A floor of NUFR comes as several large bags (cameras, IMU, lidar). This keeps only the
Ouster point cloud and packs it the way LeGO-LOAM reads it, so ~43 GB becomes a few GB:
- fields x, y, z, intensity (float32) and ring (uint16). The Ouster ROS 1 driver stores
  ring as uint8, which LeGO-LOAM's uint16 PointXYZIR cannot read ("Failed to find match
  for field 'ring'"); this converts it.
- ring is oriented so ring 0 is the lowest beam (decided from the first cloud's
  elevation angles, so it works whichever way the driver numbered them).
- no-return points (NaN / zero range) removed, is_dense = true.
- header stamps kept, unless they are more than 1 s away from the bag's record time
  (sensor-clock stamps), in which case they are shifted by one constant offset.
- uncompressed output. Bags are processed in the order given (sort them by name).

Usage:
  python nufr_lidar.py <out.bag> <in1.bag> [<in2.bag> ...] [--topic /os_cloud_node/points]
  python nufr_lidar.py --list <in.bag>          # just print the topics of a bag
Without --topic, the bag's only PointCloud2 topic is used.
"""
import argparse
from pathlib import Path

import numpy as np

from rosbags.rosbag1 import Reader, Writer
from rosbags.typesys import Stores, get_typestore

ap = argparse.ArgumentParser()
ap.add_argument('bags', nargs='+', type=Path, help='<out.bag> <in.bag>... (or just <in.bag> with --list)')
ap.add_argument('--topic', help='lidar PointCloud2 topic (default: the only one in the bag)')
ap.add_argument('--out-topic', default='/velodyne_points')
ap.add_argument('--list', action='store_true', help='print topics of the input bags and exit')
args = ap.parse_args()

ts = get_typestore(Stores.ROS1_NOETIC)
CLOUD = 'sensor_msgs/msg/PointCloud2'
Time = ts.types['builtin_interfaces/msg/Time']
PointField = ts.types['sensor_msgs/msg/PointField']
NP = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
OUT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2')])

if args.list:
    for b in args.bags:
        with Reader(b) as r:
            print(f'{b}: {r.duration / 1e9:.1f} s')
            for c in r.connections:
                print(f'  {c.topic}  {c.msgtype}  {c.msgcount}')
    raise SystemExit

dst, srcs = args.bags[0], args.bags[1:]
if not srcs:
    raise SystemExit('give the output bag first, then the input bags')
if dst.exists():
    raise SystemExit(f'{dst} already exists; delete it first')


def unpack(msg):
    names = [f.name for f in msg.fields]
    dt = np.dtype({'names': names, 'formats': ['<' + NP[f.datatype] for f in msg.fields],
                   'offsets': [f.offset for f in msg.fields], 'itemsize': msg.point_step})
    return np.frombuffer(msg.data, dtype=dt)


state = {'flip': None, 'offset': None, 'has_ring': None, 'n': 0, 'pts': 0, 'width': None}


def convert(msg, t):
    p = unpack(msg)
    names = p.dtype.names
    if state['has_ring'] is None:
        state['has_ring'] = 'ring' in names
        state['width'] = (msg.height, msg.width)
        print(f"first cloud: {msg.height} x {msg.width}, frame {msg.header.frame_id!r}, fields "
              + ', '.join(f'{f.name}:{NP[f.datatype]}' for f in msg.fields))
    r2 = p['x'] ** 2 + p['y'] ** 2 + p['z'] ** 2
    keep = np.isfinite(r2) & (r2 > 0)
    p = p[keep]
    out = np.zeros(len(p), dtype=OUT)
    for k in ('x', 'y', 'z'):
        out[k] = p[k]
    inten = 'intensity' if 'intensity' in names else ('signal' if 'signal' in names else None)
    if inten:
        out['intensity'] = p[inten]
    if state['has_ring']:
        ring = p['ring'].astype(np.uint16)
        if state['flip'] is None:
            el = np.degrees(np.arcsin(p['z'] / np.sqrt(r2[keep])))
            lo, hi = ring.min(), ring.max()
            e_lo, e_hi = np.median(el[ring == lo]), np.median(el[ring == hi])
            state['flip'] = e_lo > e_hi
            state['rmax'] = int(hi)
            print(f'ring {lo}..{hi}: ring {lo} at {e_lo:+.1f} deg, ring {hi} at {e_hi:+.1f} deg '
                  f'-> {"flipping so ring 0 is the bottom beam" if state["flip"] else "already bottom-up"}')
            print(f'vertical field of view {el.min():+.1f} .. {el.max():+.1f} deg '
                  f'(ang_bottom ~ {-el.min():.1f}, ang_res_y ~ {(el.max() - el.min()) / hi:.3f})')
        out['ring'] = state['rmax'] - ring if state['flip'] else ring
    st = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    if state['offset'] is None:
        gap = t - st
        state['offset'] = gap if abs(gap) > 1_000_000_000 else 0
        print(f'header stamp - bag time = {-gap / 1e9:+.3f} s'
              + (' -> shifting stamps to bag time' if state['offset'] else ' (kept)'))
    st += state['offset']
    fields = [PointField(name=n, offset=OUT.fields[n][1], datatype=d, count=1)
              for n, d in (('x', 7), ('y', 7), ('z', 7), ('intensity', 7), ('ring', 4))]
    if state['has_ring']:
        step, buf = OUT.itemsize, out.tobytes()
    else:  # x y z intensity only
        fields = fields[:4]
        step = 16
        buf = np.stack([out['x'], out['y'], out['z'], out['intensity']], 1).astype('<f4').tobytes()
    msg.header.stamp = Time(sec=st // 1_000_000_000, nanosec=st % 1_000_000_000)
    return ts.types[CLOUD](header=msg.header, height=1, width=len(out), fields=fields,
                           is_bigendian=False, point_step=step, row_step=step * len(out),
                           data=np.frombuffer(buf, dtype=np.uint8), is_dense=True)


with Writer(dst) as writer:
    wconn = writer.add_connection(args.out_topic, CLOUD, typestore=ts)
    for src in srcs:
        with Reader(src) as r:
            clouds = sorted({c.topic for c in r.connections if c.msgtype == CLOUD})
            topic = args.topic or (clouds[0] if len(clouds) == 1 else None)
            if topic is None:
                raise SystemExit(f'{src}: several PointCloud2 topics {clouds}; pick one with --topic')
            conns = [c for c in r.connections if c.topic == topic]
            if not conns:
                raise SystemExit(f'{src}: no {topic}; PointCloud2 topics: {clouds}')
            before = state['n']
            for c, t, raw in r.messages(connections=conns):
                msg = convert(ts.deserialize_ros1(raw, c.msgtype), t)
                writer.write(wconn, t, ts.serialize_ros1(msg, CLOUD))
                state['n'] += 1
                state['pts'] += msg.width
                if state['n'] % 200 == 0:
                    print(f"{state['n']} clouds", flush=True)
            print(f'{src.name}: {state["n"] - before} clouds from {topic}')

print(f"done: {state['n']} clouds (avg {state['pts'] / max(state['n'], 1):.0f} points) -> {dst}")
if state['width']:
    print(f"sensor grid {state['width'][0]} x {state['width'][1]}: use N_SCAN / HORIZON_SCAN to match; "
          + ('build with USE_CLOUD_RING=true' if state['has_ring'] else 'no ring field: build with USE_CLOUD_RING=false'))
