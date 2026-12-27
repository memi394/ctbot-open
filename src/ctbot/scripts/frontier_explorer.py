#!/usr/bin/env python3
"""CTBOT frontier explorer — otonom haritalama (süpürge benzeri keşif).

Sürüm 3 — iyileştirmeler:
  1) Erişilebilirlik: hedefler robotdan yalnızca BİLİNEN serbest hücrelerden
     Dijkstra ile ulaşılabilen frontier'lardan seçilir.
  2) Serbest taraf: küme centroid'i serbest hücreye yaslanır (duvar dibi hedef olmaz).
  3) Skorlama: mesafe - bilgi kazancı + costmap cezası.
  4) Histeresis: son hedefe çok yakın adaylara ceza (ping-pong engeli).
  5) Kara liste TTL: eski "ulaşılamaz" kayıtları düşer.
  6) Takılma tespiti: hedefe giderken ilerleme yoksa iptal + kara liste.

Parametreler: map_topic, robot_base_frame, min_frontier_size, min_goal_distance,
goal_timeout, give_up_after, return_home, planner_frequency, gain_weight,
cost_weight, blacklist_ttl, stuck_timeout, stuck_move_threshold
"""
import math
from collections import deque
import heapq

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, BackUp
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String

import tf2_ros


DIAG = 1.4142135623730951


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        # ---------- parametreler ----------
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('min_frontier_size', 0.08)   # m²
        # Gerçek kapı ile lidar deliğini ayırır: frontier'ın arkasındaki
        # bilinmeyen bölge bu alandan küçükse kırıntı sayılır.
        self.declare_parameter('min_unknown_area', 0.5)     # m²
        # 0,04 m² altındaki kırıntıları ve "uzak ama kazançsız" hedefleri ele:
        self.declare_parameter('min_useful_gain', 0.04)     # m²
        self.declare_parameter('min_gain_per_m', 0.02)      # m²/m
        # Arkasında bu alandan büyük bilinmeyen varsa "oda/kapı" say:
        # küçük frontier kazancına rağmen hedef kabul edilir.
        self.declare_parameter('big_unknown_area', 2.0)     # m²
        # Kapıdan görünen ama boş hücreleri erişilemeyen oda için
        # en yakın erişilebilir hücreye (kapı önü) hedef üret:
        self.declare_parameter('approach_unreachable', True)
        self.declare_parameter('approach_max_gap', 2.0)     # m
        self.declare_parameter('min_goal_distance', 0.5)    # m
        self.declare_parameter('goal_timeout', 90.0)        # s
        self.declare_parameter('give_up_after', 20.0)       # s
        # Kapsama kapısı %60 altında kalsa bile bu süre sonunda bitir:
        # aksi halde "aday yok + kapsama düşük" durumu sonsuza kadar döner.
        self.declare_parameter('hard_give_up_after', 120.0)  # s
        self.declare_parameter('relaxed_max_distance', 3.0)  # m (gevşetilmiş filtre)
        self.declare_parameter('return_home', True)
        self.declare_parameter('planner_frequency', 0.5)    # Hz
        self.declare_parameter('gain_weight', 3.0)          # 1 m² keşif = 3 m yol
        self.declare_parameter('cost_weight', 2.0)
        self.declare_parameter('blacklist_ttl', 180.0)      # s
        self.declare_parameter('stuck_timeout', 12.0)       # s
        self.declare_parameter('stuck_move_threshold', 0.15)  # m
        self.declare_parameter('min_coverage_home', 0.0)    # 0 = kapali (frontier tukenmesi esas)
        self.declare_parameter('standoff_distance', 0.45)   # duvardan once dur

        self.map_topic = self.get_parameter('map_topic').value
        self.base_frame = self.get_parameter('robot_base_frame').value
        self.min_frontier_size = self.get_parameter('min_frontier_size').value
        self.min_unknown_area = self.get_parameter('min_unknown_area').value
        self.min_useful_gain = self.get_parameter('min_useful_gain').value
        self.min_gain_per_m = self.get_parameter('min_gain_per_m').value
        self.big_unknown_area = self.get_parameter('big_unknown_area').value
        self.approach_unreachable = bool(
            self.get_parameter('approach_unreachable').value)
        self.approach_max_gap = self.get_parameter('approach_max_gap').value
        self.min_goal_distance = self.get_parameter('min_goal_distance').value
        self.goal_timeout = self.get_parameter('goal_timeout').value
        self.give_up_after = self.get_parameter('give_up_after').value
        self.hard_give_up_after = self.get_parameter('hard_give_up_after').value
        self.relaxed_max_distance = self.get_parameter('relaxed_max_distance').value
        self.return_home = self.get_parameter('return_home').value
        self.gain_weight = self.get_parameter('gain_weight').value
        self.cost_weight = self.get_parameter('cost_weight').value
        self.blacklist_ttl = self.get_parameter('blacklist_ttl').value
        self.stuck_timeout = self.get_parameter('stuck_timeout').value
        self.stuck_move = self.get_parameter('stuck_move_threshold').value
        self.min_coverage_home = self.get_parameter('min_coverage_home').value
        self.standoff = self.get_parameter('standoff_distance').value
        freq = max(0.2, float(self.get_parameter('planner_frequency').value))

        # ---------- durum ----------
        self.map = None
        self.costmap = None
        self.map_frame = 'map'
        self.blacklist = []          # [(x, y, Time)]
        self.goal_active = False
        self.goal_sent_time = None
        self.goal_start_pos = None
        self.finished = False
        self.returned_home = False
        self.goals_sent = 0
        self.no_frontier_since = None
        self.no_frontier_hard_since = None
        self.last_target = None
        self.recent_goals = deque(maxlen=6)
        self.backup_until = None
        self._goal_target = None
        self._goal_is_home = False
        self._goal_handle = None

        map_qos = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(OccupancyGrid, self.map_topic, self.map_cb, map_qos)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 self.costmap_cb, map_qos)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.backup_cli = ActionClient(self, BackUp, 'backup')
        self.marker_pub = self.create_publisher(MarkerArray, 'explore/frontiers', 10)
        self.status_pub = self.create_publisher(String, 'explore/status', 10)

        self.create_timer(1.0 / freq, self.tick)
        self.create_timer(2.0, self.heartbeat)

        self.get_logger().info(
            f'frontier_explorer v4 hazır (min_goal={self.min_goal_distance} m, '
            f'gain_w={self.gain_weight}, cost_w={self.cost_weight}, '
            f'hard_give_up={self.hard_give_up_after:.0f} s)')

    # ================= callback'ler =================
    def map_cb(self, msg):
        first = self.map is None
        self.map = msg
        self.map_frame = msg.header.frame_id or 'map'
        if first:
            self.get_logger().info(f'Harita alindi: {msg.info.width}x{msg.info.height}')

    def costmap_cb(self, msg):
        self.costmap = msg

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return None

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    # ================= kara liste =================
    def add_blacklist(self, x, y):
        self.blacklist.append((x, y, self.get_clock().now()))

    def is_blacklisted(self, x, y):
        now = self.get_clock().now()
        alive = []
        hit = False
        for bx, by, ts in self.blacklist:
            age = (now - ts).nanoseconds / 1e9
            if age > self.blacklist_ttl:
                continue                     # süresi doldu, düşür
            alive.append((bx, by, ts))
            if math.hypot(x - bx, y - by) < 0.6:
                hit = True
        self.blacklist = alive
        return hit

    # ================= harita yardımcıları =================
    def cost_at(self, wx, wy):
        if self.costmap is None:
            return 0
        info = self.costmap.info
        res = info.resolution
        ix = int((wx - info.origin.position.x) / res)
        iy = int((wy - info.origin.position.y) / res)
        if 0 <= ix < info.width and 0 <= iy < info.height:
            return self.costmap.data[iy * info.width + ix]
        return 0

    def frontier_cells(self, data, w, h):
        fs = set()
        for iy in range(1, h - 1):
            row = iy * w
            for ix in range(1, w - 1):
                i = row + ix
                if data[i] != 0:
                    continue
                if (data[i + 1] < 0 or data[i - 1] < 0 or
                        data[i + w] < 0 or data[i - w] < 0):
                    fs.add((ix, iy))
        return fs

    def dijkstra_from(self, robot):
        """Serbest hücreler üzerinden Dijkstra; {hücre: m} döner."""
        info = self.map.info
        data = self.map.data
        res = info.resolution
        w, h = info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y

        rx = int((robot[0] - ox) / res)
        ry = int((robot[1] - oy) / res)
        dist = {}
        if not (0 <= rx < w and 0 <= ry < h):
            return dist

        pq = [(0.0, rx, ry)]
        dist[(rx, ry)] = 0.0
        limit = 25.0  # m: gereksiz büyük aramaları kes
        neigh = [(-1, -1, DIAG), (0, -1, 1.0), (1, -1, DIAG),
                 (-1, 0, 1.0), (1, 0, 1.0),
                 (-1, 1, DIAG), (0, 1, 1.0), (1, 1, DIAG)]
        while pq:
            d, x, y = heapq.heappop(pq)
            if d > dist.get((x, y), 1e18):
                continue
            if d > limit:
                continue
            for dx, dy, k in neigh:
                nx, ny = x + dx, y + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                if data[ny * w + nx] != 0:
                    continue
                nd = d + k * res
                if nd < dist.get((nx, ny), 1e18):
                    dist[(nx, ny)] = nd
                    heapq.heappush(pq, (nd, nx, ny))
        return dist

    def snap_to_free_cell(self, cx, cy, max_r=6):
        """Hedefi en yakın serbest hücreye yasla."""
        info = self.map.info
        data = self.map.data
        w, h = info.width, info.height
        best = None
        best_d = 1e9
        r = max(1, int(max_r))
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                x, y = cx + dx, cy + dy
                if 0 <= x < w and 0 <= y < h and data[y * w + x] == 0:
                    d = dx * dx + dy * dy
                    if d < best_d:
                        best_d = d
                        best = (x, y)
        return best

    # ================= aday değerlendirme =================
    def cluster_frontiers(self, fs):
        clusters = []
        seen = set()
        for cell in fs:
            if cell in seen:
                continue
            q = deque([cell])
            seen.add(cell)
            cluster = []
            while q:
                cx, cy = q.popleft()
                cluster.append((cx, cy))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nb = (cx + dx, cy + dy)
                        if nb in fs and nb not in seen:
                            seen.add(nb)
                            q.append(nb)
            clusters.append(cluster)
        return clusters

    def _unknown_area_behind(self, cluster, cap=10.0):
        """Frontier'ın arkasındaki bilinmeyen bölgenin alanı (en fazla cap).

        Kapı/oda ağzında bölge büyüktür; lidar ışın aralarındaki delikler
        birkaç hücredir. Bu ayrım, küçük kazançlı kapı frontier'larının
        kırıntılarla birlikte elenmesini önler.
        """
        if cap <= 0.0 or self.map is None:
            return 0.0
        info = self.map.info
        data = self.map.data
        w, h = info.width, info.height
        res = info.resolution
        need = max(1, int(math.ceil(cap / (res * res))))

        seeds = set()
        for (x, y) in cluster:
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h:
                    idx = ny * w + nx
                    if data[idx] < 0:
                        seeds.add((nx, ny))
        if not seeds:
            return 0.0

        seen = set(seeds)
        q = deque(seeds)
        cnt = 0
        while q:
            x, y = q.popleft()
            cnt += 1
            if cnt >= need:
                return cap
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h and (nx, ny) not in seen:
                    idx = ny * w + nx
                    if data[idx] < 0:
                        seen.add((nx, ny))
                        q.append((nx, ny))
        return cnt * res * res

    def evaluate_candidates(self, robot, relax=False):
        """Her frontier kümesi için en yakın ULAŞILABİLİR hücreyi hedef al.

        Neden centroid değil: halka/arc şeklindeki kümelerde centroid serbest
        alanın ortasına (veya duvarın içine) düşer; bu da robotun kendi
        hücresine hedef vermesine ya da ulaşılamaz noktaya yol açar.
        """
        info = self.map.info
        data = self.map.data
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y

        min_size = self.min_frontier_size * (0.5 if relax else 1.0)
        min_dist = self.min_goal_distance * (0.7 if relax else 1.0)
        cost_limit = 70 if relax else 65

        fs = self.frontier_cells(data, info.width, info.height)
        if not fs:
            self.get_logger().info(f'ELEME: frontier hucresi yok (harita tamamen bilinen?) robot=({robot[0]:.2f},{robot[1]:.2f})')
            return []
        reach = self.dijkstra_from(robot)
        if not reach:
            self.get_logger().info(
                f'ELEME: reach bos - robotun hucreleri serbest degil? '
                f'robot=({robot[0]:.2f},{robot[1]:.2f})')
            return []

        cnt = dict(cells=len(fs), clusters=0, small=0, speckle=0, tiny=0,
                   lowgain=0, unreach=0, near=0, black=0, cost=0,
                   approach=0, ok=0)
        clusters = self.cluster_frontiers(fs)
        cnt['clusters'] = len(clusters)
        cands = []
        for cluster in clusters:
            gain = len(cluster) * res * res
            if gain < min_size:
                cnt['small'] += 1
                continue
            ua = self._unknown_area_behind(cluster)
            if ua < self.min_unknown_area:
                cnt['speckle'] += 1
                continue
            is_room = ua >= self.big_unknown_area
            if gain < self.min_useful_gain and not is_room:
                cnt['tiny'] += 1
                continue

            # kümenin ulaşılabilir hücreleri arasından en yakınını seç
            best_cell = None
            best_dist = 1e18
            n_unreach = 0
            for cell in cluster:
                d = reach.get(cell)
                if d is None:
                    n_unreach += 1
                    continue
                if d < min_dist:
                    continue
                if d < best_dist:
                    best_dist, best_cell = d, cell
            if best_cell is None:
                # Oda/kapı görünüyor ama boş hücreleri erişilemiyor:
                # en yakın erişilebilir hücreye (kapı önü) hedef üret.
                if (self.approach_unreachable and is_room
                        and n_unreach >= max(2, len(cluster) // 2)):
                    cx = sum(c[0] for c in cluster) / len(cluster)
                    cy = sum(c[1] for c in cluster) / len(cluster)
                    best_r = None
                    best_gap = 1e18
                    best_path = None
                    for cell, dpath in reach.items():
                        gap = math.hypot(cell[0] - cx, cell[1] - cy) * res
                        if gap < best_gap:
                            best_gap = gap
                            best_r = cell
                            best_path = dpath
                    if best_r is not None and best_gap <= self.approach_max_gap:
                        best_cell = best_r
                        best_dist = best_path
                        gain = max(gain, ua)   # oda ödülü
                        cnt['approach'] += 1
                    else:
                        if n_unreach >= len(cluster) - 1:
                            cnt['unreach'] += 1
                        else:
                            cnt['near'] += 1
                        continue
                else:
                    if n_unreach >= len(cluster) - 1:
                        cnt['unreach'] += 1
                    else:
                        cnt['near'] += 1
                    continue
            if (best_dist > 1e-6 and gain / best_dist < self.min_gain_per_m
                    and not is_room):
                cnt['lowgain'] += 1
                continue

            wx = ox + (best_cell[0] + 0.5) * res
            wy = oy + (best_cell[1] + 0.5) * res

            # stand-off: frontier duvar dibinde olabilir; hedefi 0.45 m geri cek
            dx = wx - robot[0]
            dy = wy - robot[1]
            n = math.hypot(dx, dy)
            if n > self.standoff + 0.1:
                sx = wx - (self.standoff * dx / n)
                sy = wy - (self.standoff * dy / n)
                c = self.snap_to_free_cell(
                    int((sx - ox) / res), int((sy - oy) / res))
                if c is not None:
                    wx = ox + (c[0] + 0.5) * res
                    wy = oy + (c[1] + 0.5) * res
                    d2 = reach.get(c)
                    if d2 is not None and d2 >= min_dist:
                        best_dist = d2

            if self.is_blacklisted(wx, wy):
                cnt['black'] += 1
                continue

            cost = self.cost_at(wx, wy)
            if cost >= cost_limit:
                # stand-off inflation'a girmis olabilir: frontier hucresini dene
                wx = ox + (best_cell[0] + 0.5) * res
                wy = oy + (best_cell[1] + 0.5) * res
                cost = self.cost_at(wx, wy)
                if cost >= cost_limit:
                    # Oda/kapı ise 90'a kadar (lethal=100) tolerans:
                    # duvar dibindeki kapı hücresi aksi halde eleniyor.
                    if (not is_room) or cost >= 90:
                        cnt['cost'] += 1
                        continue

            # stand-off hedefi asiri yaklastirdiysa frontier hucresini kullan
            d_final = math.hypot(wx - robot[0], wy - robot[1])
            if d_final < 0.35:
                wx = ox + (best_cell[0] + 0.5) * res
                wy = oy + (best_cell[1] + 0.5) * res

            score = best_dist - self.gain_weight * gain + self.cost_weight * (cost / 100.0)
            for (gx, gy) in self.recent_goals:
                if math.hypot(wx - gx, wy - gy) < 1.2:
                    score += 3.0        # yakin zamanda gidilen yere donme
            cnt['ok'] += 1
            cands.append({
                'score': score, 'dist': best_dist, 'gain': gain,
                'point': (wx, wy), 'cell': best_cell, 'cluster': cluster, 'cost': cost,
            })

        if not cands:
            self.get_logger().info(
                f"ELEME {cnt} reach={len(reach)} robot=({robot[0]:.2f},{robot[1]:.2f})")
        cands.sort(key=lambda c: c['score'])
        return cands

    def coverage(self):
        if self.map is None:
            return 0.0
        d = self.map.data
        known = sum(1 for v in d if v >= 0)
        return known / max(1, len(d))

    def trigger_backup(self):
        """Takildiginda 0.5 m geri cik (Nav2 backup action).

        Jazzy'de nav2_msgs/action/BackUp hedefi ROBOTUN YEREL cercevesinde bir
        Point'tir: target.x = geri mesafe (isaret otomatik negatife cevrilir),
        speed = hiz. map-cercevesi PoseStamped gondermek AttributeError verip
        node'u duskurur (eski surumdeki bug).
        """
        if not self.backup_cli.wait_for_server(timeout_sec=2.0):
            return

        goal = BackUp.Goal()
        goal.target.x = -0.5          # robot yerel cercevesinde geriye 0.5 m
        goal.speed = 0.10
        goal.time_allowance = Duration(seconds=10.0).to_msg()
        self.backup_cli.send_goal_async(goal)
        self.backup_until = self.get_clock().now() + Duration(seconds=4.0)
        self.get_logger().info('Takilma: 0.5 m geri manevra baslatildi')

    # ================= yedek strateji =================
    # ================= döngü =================
    def heartbeat(self):
        rob = self.robot_pose()
        rob_s = f'({rob[0]:.2f},{rob[1]:.2f})' if rob else 'yok'
        # DEBUG seviyesi: 2 s'de bir INFO basmak konsolu mesaj yagmuruna
        # ceviriyor; hedef secim/durum mesajlari zaten INFO'da.
        self.get_logger().debug(
            f'HB aktif={self.goal_active} hedef={self.goals_sent} robot={rob_s} '
            f'harita={"var" if self.map else "yok"} kara_liste={len(self.blacklist)} '
            f'bitti={self.finished}')

    def tick(self):
        now = self.get_clock().now()

        if self.backup_until is not None:
            if (now - self.backup_until).nanoseconds < 0:
                return
            self.backup_until = None

        if self.goal_active:
            elapsed = (now - self.goal_sent_time).nanoseconds / 1e9
            robot = self.robot_pose()
            stuck = False
            if (robot is not None and self.goal_start_pos is not None
                    and elapsed > self.stuck_timeout):
                moved = math.hypot(robot[0] - self.goal_start_pos[0],
                                   robot[1] - self.goal_start_pos[1])
                stuck = moved < self.stuck_move

            if elapsed > self.goal_timeout or stuck:
                reason = 'takildi' if stuck else 'zaman asimi'
                self.get_logger().warn(f'Hedef {reason} ({elapsed:.0f} s); iptal + kara liste')
                if self._goal_target is not None:
                    self.add_blacklist(*self._goal_target)
                if self._goal_handle is not None:
                    self._goal_handle.cancel_goal_async()
                self.goal_active = False
                self._goal_handle = None
                if stuck:
                    self.trigger_backup()
            return

        if self.finished:
            return
        if self.map is None:
            return
        robot = self.robot_pose()
        if robot is None:
            return

        cands = self.evaluate_candidates(robot)

        if not cands:
            if self.no_frontier_since is None:
                self.no_frontier_since = now
            if self.no_frontier_hard_since is None:
                self.no_frontier_hard_since = now
            waited = (now - self.no_frontier_since).nanoseconds / 1e9
            hard_waited = (now - self.no_frontier_hard_since).nanoseconds / 1e9
            self.get_logger().info(
                f'Frontier yok ({waited:.0f}/{self.give_up_after:.0f} s, '
                f'toplam {hard_waited:.0f}/{self.hard_give_up_after:.0f} s) | '
                f'robot=({robot[0]:.2f},{robot[1]:.2f})')
            self.publish_markers([], goal=None)
            if waited > 6.0 and self.goals_sent < 30:
                # Gevşetilmiş filtre yalnız yakın kırıntılar için: 6,9 m ötedeki
                # 0,08 m²'lik lidar deliğine yol vermek keşfi kilitlemesin.
                relaxed = [c for c in self.evaluate_candidates(robot, relax=True)
                           if c['dist'] <= self.relaxed_max_distance]
                if relaxed:
                    best = relaxed[0]
                    wx, wy = best['point']
                    self.get_logger().info(
                        f"Gevsetilmis filtre ile aday: ({wx:.2f},{wy:.2f}) "
                        f"yol={best['dist']:.2f} m kazanc={best['gain']:.2f} m2")
                    self.send_goal((wx, wy))
                    return
            # Kapsama kapısına takılıp sonsuza kadar beklemeyi engelle.
            if hard_waited >= self.hard_give_up_after:
                cov = self.coverage()
                msg = (f'Kesif eksik: {hard_waited:.0f} s frontier yok '
                       f'(kapsama %{cov*100:.0f})')
                if self.return_home and not self.returned_home:
                    self.get_logger().warn(msg + '; eve donuluyor.')
                    self.send_goal((0.0, 0.0), home=True)
                else:
                    self.finished = True
                    self.publish_status(msg + '; bitirildi.')
                return
            # her durumda give_up_after kadar bekle (erken eve donusu engelle)
            if waited < self.give_up_after:
                return
            # cok az hedef gondermissek kesfi bitirme, beklemeye devam et
            if self.goals_sent < 3:
                self.get_logger().info(
                    f'Yeterli kesif yok ({self.goals_sent} hedef); beklemeye devam')
                self.no_frontier_since = self.get_clock().now()
                return
            cov = self.coverage()
            if cov < self.min_coverage_home and self.goals_sent < 60:
                self.get_logger().info(
                    f'Kapsama %{cov*100:.0f} (< %{self.min_coverage_home*100:.0f}); '
                    'kesfe devam ediliyor')
                self.no_frontier_since = self.get_clock().now()
                return
            if self.return_home and not self.returned_home:
                self.get_logger().info(f'Frontier kalmadi (kapsama %{cov*100:.0f}); eve donuluyor.')
                self.send_goal((0.0, 0.0), home=True)
            else:
                self.finished = True
                self.publish_status('Kesif tamamlandi: frontier kalmadi.')
            return

        self.no_frontier_since = None
        self.no_frontier_hard_since = None
        best = cands[0]
        wx, wy = best['point']
        self.get_logger().info(
            f"{len(cands)} aday | secilen ({wx:.2f},{wy:.2f}) "
            f"yol={best['dist']:.2f} m kazanc={best['gain']:.2f} m2 "
            f"maliyet={best['cost']} skor={best['score']:.2f}")
        pts = [(self.map.info.origin.position.x + (c[0] + 0.5) * self.map.info.resolution,
                self.map.info.origin.position.y + (c[1] + 0.5) * self.map.info.resolution)
               for c in best['cluster']]
        self.publish_markers(pts, goal=(wx, wy))
        self.send_goal((wx, wy))

    # ================= hedef gönderme =================
    def send_goal(self, target, home=False):
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('navigate_to_pose sunucusu yok')
            return

        self.no_frontier_since = None
        self.no_frontier_hard_since = None

        robot = self.robot_pose()
        yaw = 0.0
        if robot is not None:
            yaw = math.atan2(target[1] - robot[1], target[0] - robot[0])

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(target[0])
        goal.pose.pose.position.y = float(target[1])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_active = True
        self.goal_sent_time = self.get_clock().now()
        self.goal_start_pos = robot
        self._goal_target = target
        self._goal_is_home = home
        self.last_target = target
        if not home:
            self.recent_goals.append((float(target[0]), float(target[1])))
            self.goals_sent += 1

        fut = self.nav.send_goal_async(goal, feedback_callback=self.feedback_cb)
        fut.add_done_callback(self.goal_response_cb)

    def feedback_cb(self, msg):
        pass

    def goal_response_cb(self, future):
        gh = future.result()
        if not gh or not gh.accepted:
            self.get_logger().warn('Hedef reddedildi; kara listeye aliniyor')
            if self._goal_target is not None:
                self.add_blacklist(*self._goal_target)
            self.goal_active = False
            return
        self._goal_handle = gh
        gh.get_result_async().add_done_callback(self.result_cb)

    def result_cb(self, future):
        status = future.result().status     # 4=SUCCEEDED 5=CANCELED 6=ABORTED
        if status == 4:
            if self._goal_is_home:
                self.returned_home = True
                self.finished = True
                self.publish_status('Eve donuldu; kesif bitti.')
            else:
                self.get_logger().info('Hedefe ulasildi.')
        elif status == 5:
            # CANCELED: sensor kaybi / hedef degisimi olabilir; kara listeye ALMA
            self.get_logger().info('Hedef iptal edildi (sensor/degisim); kara listeye alinmadi.')
        else:
            self.get_logger().warn(f'Hedef basarisiz (status={status}); kara listeye alindi.')
            if self._goal_target is not None:
                self.add_blacklist(*self._goal_target)
            # hizli hedef degistirmeyi yavaslat
            self.backup_until = self.get_clock().now() + Duration(seconds=1.0)
        self.goal_active = False
        self._goal_handle = None

    # ================= görselleştirme =================
    def publish_markers(self, points, goal=None):
        arr = MarkerArray()
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'frontier'
        m.id = 0
        m.type = Marker.POINTS
        m.action = Marker.ADD
        m.scale.x = 0.05
        m.scale.y = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.9, 1.0
        for (x, y) in points:
            p = PoseStamped().pose.position
            p.x, p.y, p.z = x, y, 0.05
            m.points.append(p)
        arr.markers.append(m)

        if goal is not None:
            g = Marker()
            g.header = m.header
            g.ns = 'goal'
            g.id = 1
            g.type = Marker.SPHERE
            g.action = Marker.ADD
            g.pose.position.x, g.pose.position.y, g.pose.position.z = goal[0], goal[1], 0.1
            g.scale.x = g.scale.y = g.scale.z = 0.25
            g.color.r, g.color.g, g.color.b, g.color.a = 1.0, 0.5, 0.0, 0.9
            arr.markers.append(g)

        self.marker_pub.publish(arr)


def main(argv=None):
    rclpy.init(args=argv)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
