#!/usr/bin/env python3
"""Güvenlik watchdog'u — sensör verisi kesilirse Nav2 hedefini iptal eder.

Neden bu tasarım:
  Önceki sürüm /cmd_vel'e sıfır basıyordu; Nav2 controller da 20 Hz komut
  yayınladığı için iki yayıncı çakışıyor (robot sürünüyor veya duruyor).
  Bu sürüm, action sunucusunun cancel_goal servisini çağırarak TÜM aktif
  NavigateToPose hedeflerini iptal eder; controller kendisi durur.

Parametreler: scan_topic, scan_timeout, enabled
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from action_msgs.srv import CancelGoal


class SafetyWatchdog(Node):
    def __init__(self):
        super().__init__('safety_watchdog')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('scan_timeout', 1.5)
        self.declare_parameter('enabled', True)

        scan_topic = self.get_parameter('scan_topic').value
        self.timeout = float(self.get_parameter('scan_timeout').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, scan_topic, self.scan_cb, qos)

        self.cancel_cli = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.status_pub = self.create_publisher(String, 'safety/status', 10)

        self.last_scan = None
        self.blocked = False
        self.create_timer(0.1, self.tick)          # 10 Hz kontrol
        self.create_timer(2.0, self.debug_tick)

        self.get_logger().info(
            f'safety_watchdog hazır (enabled={self.enabled}, timeout={self.timeout}s)')

    def scan_cb(self, msg):
        self.last_scan = self.get_clock().now()
        if self.blocked:
            self.blocked = False
            self.status_pub.publish(String(data='sensor ok'))
            self.get_logger().info('Sensör geri geldi: hedefler yeniden gönderilebilir')

    def tick(self):
        if not self.enabled:
            return
        if self.last_scan is None:
            age = 1e9
        else:
            age = (self.get_clock().now() - self.last_scan).nanoseconds / 1e9
        if age <= self.timeout:
            return
        if self.blocked:
            return

        self.blocked = True
        self.status_pub.publish(String(data='SENSOR LOST -> goals cancelled'))
        self.get_logger().warn(
            f'Sensör verisi {age:.1f} s gelmedi: aktif Nav2 hedefleri iptal ediliyor')
        if self.cancel_cli.service_is_ready():
            req = CancelGoal.Request()      # boş goal_info = tüm hedefler
            self.cancel_cli.call_async(req)

    def debug_tick(self):
        # DEBUG seviyesi: saglikliyken 2 s'de bir INFO gürültü.
        if self.last_scan is None:
            self.get_logger().debug('DEBUG: /scan hic alinmadi')
        else:
            age = (self.get_clock().now() - self.last_scan).nanoseconds / 1e9
            self.get_logger().debug(f'DEBUG: son scan {age:.2f} s once')


def main(argv=None):
    rclpy.init(args=argv)
    n = SafetyWatchdog()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
