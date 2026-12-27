#!/usr/bin/env python3
"""Geniş kovaryanslı /initialpose gönder (global relokalizasyon).

AMCL yerel bir filtredir; RViz'in '2D Pose Estimate' aracı ~0,5 m kovaryans
gönderdiği için uzaktaki gerçek konumu bulamaz. Bu araç, std (m) parametresiyle
parçacıkları geniş alana yayar.

Kullanım:
  python3 tools/set_initial_pose.py X Y YAW [STD]
  python3 tools/set_initial_pose.py --global [X Y YAW]
Örnek:
  python3 tools/set_initial_pose.py 1.0 2.0 0.0 2.0
  python3 tools/set_initial_pose.py --global          # harita merkezinden 6 m std
"""
import math
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    argv = sys.argv[1:]
    glob = '--global' in argv
    if glob:
        argv = [a for a in argv if a != '--global']
    x = float(argv[0]) if len(argv) > 0 else 0.0
    y = float(argv[1]) if len(argv) > 1 else 0.0
    yaw = float(argv[2]) if len(argv) > 2 else 0.0
    std = float(argv[3]) if len(argv) > 3 else (20.0 if glob else 2.0)
    std_yaw = max(1.0 if glob else 0.5, std)

    rclpy.init()
    n = Node('set_initial_pose')
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = n.get_clock().now().to_msg()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

    cov = [0.0] * 36
    cov[0] = std * std          # x
    cov[7] = std * std          # y
    cov[35] = std_yaw * std_yaw  # yaw
    msg.pose.covariance = cov

    # birkaç kez yayınla (transient değil)
    for _ in range(5):
        pub.publish(msg)
        rclpy.spin_once(n, timeout_sec=0.1)

    print(f'initialpose gonderildi: x={x} y={y} yaw={yaw} std={std} m')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
