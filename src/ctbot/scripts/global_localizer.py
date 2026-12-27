#!/usr/bin/env python3
"""Global lokalizasyon: bilinmeyen bir noktadan haritada kendini bulma.

Yöntem (likelihood-field tabanlı çoklu hipotez):
  1) /map'ten dolu hücrelere mesafe alanı (Dijkstra/BFS) çıkar.
  2) Haritadaki serbest hücrelerden N rastgele poz (x, y, yaw) örnekle.
  3) Her poz için lidar taramasını haritaya projeksiyonla puanla:
       skor = Σ exp(-(d_i/σ)²)
     (d_i: ışın ucunun en yakın dolu hücreye mesafesi)
  4) En iyi K adayı küçük aralıklarla iyileştir.
  5) En iyi pozu /initialpose olarak yayınla (AMCL oradan yakınsar).

Kullanım:
  ros2 run ctbot global_localizer.py
  ros2 service call /global_localize std_srvs/srv/Trigger
"""
import math
import random
import time
import heapq
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseArray
from std_srvs.srv import Trigger
import tf2_ros

from action_msgs.srv import CancelGoal


class GlobalLocalizer(Node):
    def __init__(self):
        super().__init__('global_localizer')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('num_samples', 2500)
        self.declare_parameter('num_beams', 360)
        self.declare_parameter('sigma_m', 0.15)
        self.declare_parameter('top_k', 5)
        # Kaba on bilgi: >0 ise arama bu yaricap icinde yapilir
        self.declare_parameter('prior_x', 0.0)
        self.declare_parameter('prior_y', 0.0)
        self.declare_parameter('prior_radius', 0.0)
        self.declare_parameter('auto_spin', False)   # 90 derece donup belirsizligi kir

        self.map = None
        self.scan = None
        self.dist_field = None      # metres to nearest occupied cell
        self.free_cells = []

        self.map_qos = QoSProfile(depth=1,
                                  reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        scan_qos = QoSProfile(depth=5,
                              reliability=ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(OccupancyGrid,
                                 self.get_parameter('map_topic').value,
                                 self.map_cb, self.map_qos)
        self.create_subscription(LaserScan,
                                 self.get_parameter('scan_topic').value,
                                 self.scan_cb, scan_qos)

        self.initial_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        # auto-spin /cmd_vel yayinimizi tutar (her cagride yeni publisher uretmemek icin)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # spin sirasında controller_server ile cmd_vel cakismasin diye
        # aktif NavigateToPose hedeflerini bu servis ile iptal ederiz
        # (safety_watchdog ile ayni yontem; bos istek = tum hedefler).
        self.cancel_cli = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_service(Trigger, '/global_localize', self.srv_cb)
        self.get_logger().info(
            'global_localizer hazır: /global_localize servisi ile calistir')

    # ---------------- veri ----------------
    def map_cb(self, msg):
        self.map = msg
        self.dist_field = None      # yeni haritada yeniden hesapla

    def scan_cb(self, msg):
        self.scan = msg

    # ---------------- yardımcılar ----------------
    def build_distance_field(self):
        """Dolu hücrelere metre cinsinden mesafe (çok kaynaklı Dijkstra)."""
        info = self.map.info
        w, h, res = info.width, info.height, info.resolution
        dist = [1e9] * (w * h)
        pq = []
        d = self.map.data
        for i, v in enumerate(d):
            if v >= 65:                 # occupied
                dist[i] = 0.0
                pq.append((0.0, i))
        heapq.heapify(pq)
        neigh = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        while pq:
            dm, i = heapq.heappop(pq)
            if dm > dist[i]:
                continue
            x, y = i % w, i // w
            for dx, dy, k in neigh:
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h:
                    ni = ny * w + nx
                    nd = dm + k * res
                    if nd < dist[ni]:
                        dist[ni] = nd
                        heapq.heappush(pq, (nd, ni))
        self.dist_field = dist
        self.free_cells = [i for i, v in enumerate(d) if v == 0]
        self.get_logger().info(
            f'distance field hazır: {len(self.free_cells)} serbest hücre')

    def lidar_offset(self):
        """base_link → lidar (x, y, yaw)."""
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'lidar', Time())
        except Exception:
            return (0.0, 0.0, 0.0)
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def score_pose(self, x, y, yaw, beams, off):
        ca, sa = math.cos(yaw), math.sin(yaw)
        lx, ly, lyaw = off
        score = 0.0
        hits = 0
        for ang, r in beams:
            a = ang + lyaw
            px = lx + r * math.cos(a)
            py = ly + r * math.sin(a)
            wx = x + px * ca - py * sa
            wy = y + px * sa + py * ca
            fm = self.dist_at(wx, wy)
            if fm is None:
                continue
            score += math.exp(-(fm / self.sigma) ** 2)
            hits += 1
        return score / max(1, hits)

    def dist_at(self, wx, wy):
        info = self.map.info
        ix = int((wx - info.origin.position.x) / info.resolution)
        iy = int((wy - info.origin.position.y) / info.resolution)
        if 0 <= ix < info.width and 0 <= iy < info.height:
            return self.dist_field[iy * info.width + ix]
        return None

    def current_beams(self, n_beams=None):
        if self.scan is None:
            return []
        n_beams = n_beams or int(self.get_parameter('num_beams').value)
        ranges = self.scan.ranges
        step = max(1, len(ranges) // n_beams)
        beams = []
        for i in range(0, len(ranges), step):
            r = ranges[i]
            if not math.isfinite(r):
                continue
            if r < self.scan.range_min or r > self.scan.range_max:
                continue
            beams.append((self.scan.angle_min + i * self.scan.angle_increment, r))
        return beams

    def publish_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map.header.frame_id or 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = 0.15 ** 2
        cov[7] = 0.15 ** 2
        cov[35] = 0.10 ** 2
        msg.pose.covariance = cov
        for _ in range(3):
            self.initial_pub.publish(msg)

    def spin_and_refine(self, candidates, off):
        self.get_logger().info('auto-spin: 90 derece donus basliyor')
        # ONCE aktif Nav2 hedeflerini iptal et: controller_server 20 Hz
        # cmd_vel yayinliyor; iptal etmeden spin basarsak iki yayinci
        # cakisir (S4'deki gibi robot surunur/durur).
        if self.cancel_cli.service_is_ready():
            self.cancel_cli.call_async(CancelGoal.Request())   # bos = tum hedefler
            time.sleep(0.3)          # controller durana kadar bekle
        else:
            self.get_logger().warn(
                'auto-spin: cancel_goal servisi yok; cmd_vel cakisma riski')
        end = time.time() + 1.6
        while time.time() < end:
            m = Twist()
            m.angular.z = 1.0
            self.cmd_pub.publish(m)
            time.sleep(0.05)
        self.cmd_pub.publish(Twist())
        time.sleep(1.0)                 # yeni tarama gelsin
        beams = self.current_beams()
        if len(beams) < 20:
            self.get_logger().warn('auto-spin: yeterli tarama yok')
            return
        best = None
        for (s, x, y, yaw) in candidates:
            for dx in (-0.06, 0.0, 0.06):
                for dy in (-0.06, 0.0, 0.06):
                    for dyaw in (-0.05, 0.0, 0.05):
                        sc = self.score_pose(x + dx, y + dy, yaw + dyaw, beams, off)
                        if best is None or sc > best[0]:
                            best = (sc, x + dx, y + dy, yaw + dyaw)
        if best is None:
            return
        s, bx, by, byaw = best
        self.publish_pose(bx, by, byaw)
        self.get_logger().info(
            f'auto-spin sonucu: ({bx:.2f},{by:.2f}) yaw={byaw:.2f} skor={s:.3f}')

    # ---------------- servis ----------------
    def srv_cb(self, request, response):
        if self.map is None or self.scan is None:
            response.success = False
            response.message = 'harita veya tarama yok'
            return response
        if self.dist_field is None:
            self.build_distance_field()

        t0 = time.time()
        self.sigma = float(self.get_parameter('sigma_m').value)
        n_samples = int(self.get_parameter('num_samples').value)
        n_beams = int(self.get_parameter('num_beams').value)
        top_k = int(self.get_parameter('top_k').value)

        beams = self.current_beams(n_beams)
        if len(beams) < 20:
            response.success = False
            response.message = f'yetersiz ışın: {len(beams)}'
            return response

        off = self.lidar_offset()
        rng = random.Random(1234)

        info = self.map.info
        res = info.resolution
        ox = info.origin.position.x
        oy = info.origin.position.y

        prior_x = float(self.get_parameter('prior_x').value)
        prior_y = float(self.get_parameter('prior_y').value)
        prior_r = float(self.get_parameter('prior_radius').value)

        pool = self.free_cells
        if prior_r > 0.0:
            pool = []
            for cell in self.free_cells:
                cx, cy = cell % info.width, cell // info.width
                wx = ox + (cx + 0.5) * res
                wy = oy + (cy + 0.5) * res
                if math.hypot(wx - prior_x, wy - prior_y) <= prior_r:
                    pool.append(cell)
            if not pool:
                response.success = False
                response.message = f'prior bolgesinde serbest hucre yok (r={prior_r})'
                return response
            self.get_logger().info(
                f'prior filtre: ({prior_x:.1f},{prior_y:.1f}) r={prior_r:.1f} -> {len(pool)} hucre')

        scored = []
        for _ in range(n_samples):
            cell = rng.choice(pool)
            cx, cy = cell % info.width, cell // info.width
            wx = ox + (cx + 0.5) * res
            wy = oy + (cy + 0.5) * res
            yaw = rng.uniform(-math.pi, math.pi)
            scored.append((self.score_pose(wx, wy, yaw, beams, off), wx, wy, yaw))
        scored.sort(key=lambda s: s[0], reverse=True)

        # yerel iyileştirme (ince)
        refined = []
        for sc, bx, by, byaw in scored[:top_k]:
            best = None
            for dx in (-0.10, -0.05, 0.0, 0.05, 0.10):
                for dy in (-0.10, -0.05, 0.0, 0.05, 0.10):
                    for dyaw in (-0.10, -0.05, 0.0, 0.05, 0.10):
                        s = self.score_pose(bx + dx, by + dy, byaw + dyaw,
                                            beams, off)
                        if best is None or s > best[0]:
                            best = (s, bx + dx, by + dy, byaw + dyaw)
            refined.append(best)
        refined.sort(key=lambda x: x[0], reverse=True)

        # belirsizlik: 90 dereceden fazla farkli, skoru yaklasik esit aday var mi?
        s, bx, by, byaw = refined[0]
        ambiguous = False
        for s2, x2, y2, yaw2 in refined[1:]:
            dy = abs(math.atan2(math.sin(yaw2 - byaw), math.cos(yaw2 - byaw)))
            if dy > math.pi / 2 and s2 > 0.9 * s:
                ambiguous = True
                self.get_logger().warn(
                    f'BELIRSIZ: alternatif ({x2:.2f},{y2:.2f},yaw={yaw2:.2f}) '
                    f'skor={s2:.3f} ~ secilen skor={s:.3f}')
        self.publish_pose(bx, by, byaw)

        dt = time.time() - t0
        response.success = True
        auto = bool(self.get_parameter('auto_spin').value)
        tag = ' [BELIRSIZ]' if ambiguous else ''
        if prior_r > 0.0:
            tag += ' [prior r=%.1f]' % prior_r
        if auto and ambiguous:
            threading.Thread(target=self.spin_and_refine,
                             args=(refined, off), daemon=True).start()
            tag += ' [auto-spin]'
        response.message = (f'global lokalizasyon: ({bx:.2f},{by:.2f}) '
                            f'yaw={byaw:.2f} skor={s:.3f} ({dt:.1f} s){tag}')
        self.get_logger().info(response.message)
        return response


def main(argv=None):
    rclpy.init(args=argv)
    n = GlobalLocalizer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
