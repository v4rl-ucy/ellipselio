#!/usr/bin/env python3
"""Build a LiDAR+IMU ROS 2 bag from the Oxford Spires 'raw' files (no camera data).

Inputs (public on Hugging Face, no account needed, see docker/fetch_spires.sh):
  <seq>/raw/lidar-clouds.zip   Hesai QT64 scans, one binary PCD per scan, named <sec>.<nsec>.pcd,
                               fields x y z _ intensity _ timestamp ring _  (48-byte points,
                               same layout as the hesai_ros_driver PointCloud2;
                               repacked here to 32-byte points)
  <seq>/raw/imu.csv            Alphasense IMU, secs,nsecs,acc_xyz [m/s^2],gyr_xyz [rad/s]
Output: ROS 2 bag (sqlite3) with /hesai/pandar and /alphasense_driver_ros/imu, the topics
expected by config/qt64_spires.yaml.

usage: spires_to_ros2bag.py <lidar-clouds.zip> <imu.csv> <out_bag_dir> [max_seconds]
"""
import csv
import sys
import zipfile

import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

ts = get_typestore(Stores.ROS2_HUMBLE)
PC2 = ts.types['sensor_msgs/msg/PointCloud2']
PF = ts.types['sensor_msgs/msg/PointField']
IMU = ts.types['sensor_msgs/msg/Imu']
HDR = ts.types['std_msgs/msg/Header']
TIME = ts.types['builtin_interfaces/msg/Time']
V3 = ts.types['geometry_msgs/msg/Vector3']
Q = ts.types['geometry_msgs/msg/Quaternion']


def stamp(ns):
    return TIME(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))


def parse_pcd(raw):
    i = raw.index(b'DATA binary\n') + len(b'DATA binary\n')
    hdr = raw[:i].decode()
    h = dict(l.split(' ', 1) for l in hdr.strip().splitlines() if not l.startswith('#'))
    assert h['FIELDS'].split() == ['x', 'y', 'z', '_', 'intensity', '_', 'timestamp', 'ring', '_'], h['FIELDS']
    n = int(h['POINTS'])
    src = np.frombuffer(raw[i:i + 48 * n], dtype=np.uint8).reshape(n, 48)
    # repack to a 32-byte point (x y z intensity | timestamp | ring) to cut bag size/IO by a third
    out = np.zeros((n, 32), dtype=np.uint8)
    out[:, 0:12] = src[:, 0:12]
    out[:, 12:16] = src[:, 16:20]
    out[:, 16:24] = src[:, 24:32]
    out[:, 24:26] = src[:, 32:34]
    return n, out.reshape(-1)


def main():
    zpath, imupath, out = sys.argv[1:4]
    max_s = float(sys.argv[4]) if len(sys.argv) > 4 else 1e12
    fields = [PF(name='x', offset=0, datatype=7, count=1), PF(name='y', offset=4, datatype=7, count=1),
              PF(name='z', offset=8, datatype=7, count=1), PF(name='intensity', offset=12, datatype=7, count=1),
              PF(name='timestamp', offset=16, datatype=8, count=1), PF(name='ring', offset=24, datatype=4, count=1)]
    z = zipfile.ZipFile(zpath)
    names = sorted(n for n in z.namelist() if n.endswith('.pcd'))
    lid_ts = [(int(b.split('.')[0]) * 1_000_000_000 + int(b.split('.')[1]), n)
              for n in names for b in [n.rsplit('/', 1)[-1][:-4]]]
    lid_ts.sort()
    t0 = lid_ts[0][0]
    imu = []
    with open(imupath) as f:
        for r in csv.DictReader(f):
            t = int(r['secs']) * 1_000_000_000 + int(r['nsecs'])
            imu.append((t, [float(r[k]) for k in ('acc_x', 'acc_y', 'acc_z', 'ang_vel_x', 'ang_vel_y', 'ang_vel_z')]))
    imu.sort()
    tend = t0 + int(max_s * 1e9)
    events = [(t, 0, v) for t, v in imu if t0 - 1_000_000_000 <= t <= tend + 200_000_000] + \
             [(t, 1, n) for t, n in lid_ts if t <= tend]
    events.sort(key=lambda e: (e[0], e[1]))
    cov0 = np.zeros(9)
    nl = ni = 0
    with Writer(out, version=8) as w:
        ci = w.add_connection('/alphasense_driver_ros/imu', IMU.__msgtype__, typestore=ts)
        cl = w.add_connection('/hesai/pandar', PC2.__msgtype__, typestore=ts)
        for t, kind, v in events:
            if kind == 0:
                m = IMU(header=HDR(stamp=stamp(t), frame_id='imu'),
                        orientation=Q(x=0., y=0., z=0., w=1.), orientation_covariance=cov0.copy(),
                        angular_velocity=V3(x=v[3], y=v[4], z=v[5]), angular_velocity_covariance=cov0.copy(),
                        linear_acceleration=V3(x=v[0], y=v[1], z=v[2]), linear_acceleration_covariance=cov0.copy())
                w.write(ci, t, ts.serialize_cdr(m, IMU.__msgtype__))
                ni += 1
            else:
                n, data = parse_pcd(z.read(v))
                m = PC2(header=HDR(stamp=stamp(t), frame_id='hesai_lidar'), height=1, width=n, fields=fields,
                        is_bigendian=False, point_step=32, row_step=32 * n, data=data, is_dense=True)
                w.write(cl, t, ts.serialize_cdr(m, PC2.__msgtype__))
                nl += 1
                if nl % 500 == 0:
                    print(f'[convert] {nl} scans', flush=True)
    print(f'[convert] wrote {nl} scans, {ni} imu msgs, {(events[-1][0]-events[0][0])/1e9:.1f} s -> {out}')


if __name__ == '__main__':
    main()
