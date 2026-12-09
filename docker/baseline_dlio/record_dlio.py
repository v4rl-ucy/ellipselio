#!/usr/bin/env python3
"""Record DLIO odometry (/dlio/odom_node/odom) as a TUM file."""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry


class Rec(Node):
    def __init__(self, out):
        super().__init__('dlio_recorder')
        self.f = open(f'{out}/traj.tum', 'w')
        self.create_subscription(Odometry, '/dlio/odom_node/odom', self.cb, QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))

    def cb(self, m):
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.f.write(f'{s:.9f} {p.x} {p.y} {p.z} {q.x} {q.y} {q.z} {q.w}\n')


def main():
    rclpy.init()
    n = Rec(sys.argv[1])
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.f.close()


if __name__ == '__main__':
    main()
