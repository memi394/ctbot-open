#!/usr/bin/env python3
"""odom → base_footprint TF yayıncısı (Pi tarafı).

Neden ayrı node: ESP32 micro-ROS ile /odom yayınlar; ancak tf2_msgs
micro-ROS'ta pratik değildir. Bu küçük node /odom'u TF'e çevirir, böylece
ESP32 firmware'i sadece odometry ile ilgilenir.

Parametreler: odom_topic, odom_frame, base_frame
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, topic, self.cb, 20)
        self.get_logger().info(
            f'odom_tf_broadcaster hazır: {topic} -> {self.odom_frame}->{self.base_frame}')

    def cb(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(t)


def main(argv=None):
    rclpy.init(args=argv)
    n = OdomTfBroadcaster()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
