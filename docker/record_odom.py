#!/usr/bin/env python3
"""Record EllipseLIO outputs to files: per-scan KF pose (tf odom_ellipselio->imu_ellipselio) as TUM,
IMU-rate odometry (/ellipselio_odom) as TUM, and /analytics per-scan timing as CSV."""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from ellipselio.msg import EllipseLioAnalytics


def t(st):
    return st.sec + st.nanosec * 1e-9


class Rec(Node):
    def __init__(self, out):
        super().__init__('ellipselio_recorder')
        self.kf = open(f'{out}/traj_kf.tum', 'w')
        self.od = open(f'{out}/traj_imu.tum', 'w')
        self.an = open(f'{out}/analytics.csv', 'w')
        self.an.write('stamp,scan_size,map_size,kf_iterations,imu_time,state_time,map_time,total_time,'
                      'total_mean,total_max,lid_freq,odom_freq,ram_usage,cpu_usage\n')
        self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=1000))
        self.create_subscription(Odometry, '/ellipselio_odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(EllipseLioAnalytics, '/analytics', self.on_an, qos_profile_sensor_data)
        self.last_kf = None

    def on_tf(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id.endswith('/imu_ellipselio'):
                ts = t(tr.header.stamp)
                if ts == self.last_kf:
                    continue
                self.last_kf = ts
                p, q = tr.transform.translation, tr.transform.rotation
                self.kf.write(f'{ts:.9f} {p.x} {p.y} {p.z} {q.x} {q.y} {q.z} {q.w}\n')

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.od.write(f'{t(m.header.stamp):.9f} {p.x} {p.y} {p.z} {q.x} {q.y} {q.z} {q.w}\n')

    def on_an(self, a):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.an.write(f'{now:.3f},{a.scan_size},{a.map_size},{a.kf_iterations},{a.imu_time},{a.state_time},'
                      f'{a.map_time},{a.total_time},{a.total_mean},{a.total_max},{a.lid_freq},{a.odom_freq},'
                      f'{a.ram_usage},{a.cpu_usage}\n')

    def close(self):
        for f in (self.kf, self.od, self.an):
            f.close()


def main():
    rclpy.init()
    n = Rec(sys.argv[1])
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.close()


if __name__ == '__main__':
    main()
