#!/usr/bin/env python3
"""Nav2 Route Server ile grafik rotası çalıştırıcı.

Akış:
  1) (isteğe bağlı) başlangıç düğümüne NavigateToPose
  2) ComputeAndTrackRoute (start_id -> goal_id); yol ilk feedback'ten alınır
  3) SmoothPath (SimpleSmoother, çarpışma kontrollü)
  4) FollowPath (RPP) — rota takibiyle paralel
  5) bitince hız limitini sıfırla

Kullanım:
  ros2 run ctbot route_runner.py --start-id 0 --goal-id 5
  ros2 run ctbot route_runner.py --start-id 0 --goal-id 11 --no-smooth
  ros2 run ctbot route_runner.py --graph /path/active.geojson --start-id 0 --goal-id 5
"""
import argparse
import json
import signal
import math
import os
import sys
import time

import rclpy
import tf2_ros
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy)
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from nav2_msgs.action import (NavigateToPose, ComputeRoute,
                              ComputePathToPose, SmoothPath, FollowPath)
from nav2_msgs.msg import SpeedLimit


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class RouteRunner(Node):
    def __init__(self, graph_path, use_sim=True):
        super().__init__(
            'route_runner',
            parameter_overrides=[Parameter(name='use_sim_time', value=use_sim)])
        self.graph_path = graph_path
        self.nodes = self.load_nodes(graph_path)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.last_amcl = None
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
        self.path_pub = self.create_publisher(
            Path, '/route/path',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.route_client = ActionClient(self, ComputeRoute, 'compute_route')
        self.plan_client = ActionClient(
            self, ComputePathToPose, 'compute_path_to_pose')
        self.smooth_client = ActionClient(self, SmoothPath, 'smooth_path')
        self.follow_client = ActionClient(self, FollowPath, 'follow_path')
        self.follow_handle = None

        self.route_path = None
        self.route_handle = None
        self.follow_handle = None
        self.last_feedback = None

    # ------------------------------------------------------------ graph
    @staticmethod
    def load_nodes(path):
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
        nodes = {}
        for ft in data.get('features', []):
            props = ft.get('properties', {})
            geo = ft.get('geometry', {})
            if geo.get('type') == 'Point' and 'id' in props:
                x, y = geo['coordinates'][:2]
                nodes[int(props['id'])] = (float(x), float(y))
        return nodes

    # ------------------------------------------------------------ helpers
    def set_speed_limit(self, value):
        m = SpeedLimit()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.percentage = False
        m.speed_limit = float(value)
        self.speed_pub.publish(m)

    def publish_path(self, path):
        if path is not None:
            path.header.stamp = self.get_clock().now().to_msg()
            for ps in path.poses:
                ps.header.stamp = path.header.stamp
            self.path_pub.publish(path)

    def wait_action(self, client, name, timeout=8.0):
        if not client.wait_for_server(timeout_sec=timeout):
            self.get_logger().error(f'{name} action sunucusu yok')
            return False
        return True

    # ------------------------------------------------------------ steps
    def goto_pose(self, x, y, yaw=0.0):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        fut = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('NavigateToPose reddedildi')
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=120.0)
        status = rf.result().status if rf.done() else None
        ok = status == GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info(f'başlangıca varış: {status} ({"OK" if ok else "FAIL"})')
        return ok

    def compute_route_nodes(self, start_id, goal_id):
        """Route Server'dan düğüm sırasını al (geometri değil)."""
        if not self.wait_action(self.route_client, 'compute_route'):
            return None
        goal = ComputeRoute.Goal()
        goal.start_id = int(start_id)
        goal.goal_id = int(goal_id)
        goal.use_start = True
        goal.use_poses = True
        now = self.get_clock().now().to_msg()
        for ps, (x, y) in ((goal.start, self.nodes[start_id]),
                           (goal.goal, self.nodes[goal_id])):
            ps.header.frame_id = 'map'
            ps.header.stamp = now
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
        fut = self.route_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('ComputeRoute reddedildi')
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=15.0)
        res = rf.result().result
        code = getattr(res, 'error_code', 0)
        if code != 0 or not res.route.nodes:
            self.get_logger().error(
                f'ComputeRoute başarısız: kod {code} {getattr(res, "error_msg", "")}')
            return None
        return [int(n.nodeid) for n in res.route.nodes]

    def plan_path(self, start_xy, goal_xy):
        """İki nokta arasını NavFn ile duvarlardan dolaşarak planla."""
        if not self.wait_action(self.plan_client, 'compute_path_to_pose'):
            return None
        goal = ComputePathToPose.Goal()
        now = self.get_clock().now().to_msg()
        for ps, (x, y) in ((goal.start, start_xy), (goal.goal, goal_xy)):
            ps.header.frame_id = 'map'
            ps.header.stamp = now
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
        goal.planner_id = 'GridBased'
        goal.use_start = True
        fut = self.plan_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('ComputePathToPose reddedildi')
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=15.0)
        res = rf.result().result
        if getattr(res, 'error_code', 0) != 0 or len(res.path.poses) < 2:
            self.get_logger().error(
                f'planner başarısız: {getattr(res, "error_code", "?")} '
                f'{getattr(res, "error_msg", "")}')
            return None
        return res.path

    def plan_route_leg(self, start_id, goal_id):
        """Grafik sırası + aralarda serbest alan planı."""
        ids = self.compute_route_nodes(start_id, goal_id)
        if ids is None:
            return None, None
        self.get_logger().info(f'grafik sırası: {ids}')
        combined = None
        for a, b in zip(ids, ids[1:]):
            if a not in self.nodes or b not in self.nodes:
                self.get_logger().error(f'düğüm yok: {a} veya {b}')
                return None, None
            leg = self.plan_path(self.nodes[a], self.nodes[b])
            if leg is None:
                self.get_logger().error(
                    f'planlayıcı bacak başarısız: {a}->{b} '
                    f'{self.nodes[a]} -> {self.nodes[b]}')
                return None, None
            self.get_logger().info(
                f'plan {a}->{b}: {len(leg.poses)} nokta')
            if combined is None:
                combined = leg
            else:
                combined.poses.extend(leg.poses[1:])
        if combined is None:
            return None, None
        combined.header.frame_id = 'map'
        combined.header.stamp = self.get_clock().now().to_msg()
        return combined, ids

    def smooth(self, path):
        if not self.wait_action(self.smooth_client, 'smooth_path'):
            return path
        goal = SmoothPath.Goal()
        goal.path = path
        goal.smoother_id = 'simple_smoother'
        goal.max_smoothing_duration = Duration(sec=2, nanosec=0)
        goal.check_for_collisions = True
        fut = self.smooth_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().warn('smooth reddedildi; ham yol')
            return path
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=20.0)
        res = rf.result().result
        if res.error_code == 0 and res.was_completed and len(res.path.poses) > 1:
            self.get_logger().info(f'smooth OK: {len(res.path.poses)} nokta')
            return res.path
        self.get_logger().warn(
            f'smooth başarısız (kod {res.error_code} {res.error_msg}); ham yol')
        return path

    def follow(self, path):
        if not self.wait_action(self.follow_client, 'follow_path'):
            return False
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        goal.progress_checker_id = 'progress_checker'
        self.publish_path(path)
        fut = self.follow_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error('FollowPath reddedildi')
            return False
        self.follow_handle = gh
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=180.0)
        self.follow_handle = None
        if not rf.done():
            self.get_logger().error('FollowPath zaman aşımı')
            gh.cancel_goal_async()
            return False
        res = rf.result()
        ok = res.status == GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info(
            f'FollowPath: {res.status} kod {res.result.error_code} '
            f'{res.result.error_msg}')
        return ok

    def cancel_route(self):
        if self.route_handle is not None:
            self.route_handle.cancel_goal_async()
            self.route_handle = None

    def cancel_follow(self):
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None

    def amcl_cb(self, msg):
        q = msg.pose.pose.orientation
        self.last_amcl = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y),
                       1 - 2 * (q.y * q.y + q.z * q.z)))

    def robot_pose(self):
        for _ in range(10):
            try:
                tr = self.tf_buffer.lookup_transform(
                    'map', 'base_link', Time(), Duration(seconds=0.3))
                q = tr.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
                return (tr.transform.translation.x,
                        tr.transform.translation.y, yaw)
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        if self.last_amcl is not None:
            self.get_logger().warn('recovery: TF yok, son /amcl_pose kullanılıyor')
            return self.last_amcl
        return None

    def recover_leg(self, goal_id, do_smooth=True):
        """Engel sonrası: mevcut pozdan hedef düğüme yeniden planla."""
        goal_xy = self.nodes[goal_id]
        for attempt in range(1, 4):
            if not rclpy.ok():
                return False
            pose = self.robot_pose()
            if pose is None:
                self.get_logger().warn('recovery: robot pozu yok')
                time.sleep(0.5)
                continue
            self.get_logger().warn(
                f'recovery {attempt}/3: ({pose[0]:.2f},{pose[1]:.2f}) '
                f'-> {goal_id} {goal_xy}')
            # global costmap'in engeli görmesi için kısa bekleme
            time.sleep(0.5)
            path = self.plan_path((pose[0], pose[1]), goal_xy)
            if path is None:
                self.get_logger().warn('recovery: planner yol bulamadı')
                continue
            if do_smooth:
                path = self.smooth(path)
            if self.follow(path):
                self.get_logger().info('recovery: yeni yolla hedefe ulaşıldı')
                return True
            time.sleep(0.5)
        # son çare: BT recovery (backup/spin/replan)
        self.get_logger().warn('recovery: NavigateToPose (BT) deneniyor')
        return self.goto_pose(*goal_xy)

    def orient_path(self, path):
        """Yol pozlarının yönünü güzergâh teğetine çevir (yaw=0 sıçramasın)."""
        n = len(path.poses)
        if n < 2:
            return
        for i, ps in enumerate(path.poses):
            if i < n - 1:
                dx = path.poses[i + 1].pose.position.x - ps.pose.position.x
                dy = path.poses[i + 1].pose.position.y - ps.pose.position.y
            else:
                dx = ps.pose.position.x - path.poses[i - 1].pose.position.x
                dy = ps.pose.position.y - path.poses[i - 1].pose.position.y
            yaw = math.atan2(dy, dx) if (abs(dx) + abs(dy)) > 1e-6 else 0.0
            ps.pose.orientation.x = 0.0
            ps.pose.orientation.y = 0.0
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)

    def run_continuous(self, a, b, do_smooth=True, navigate=False):
        """Tek FollowPath ile a->b; engelde sıradaki düğüme recovery."""
        if navigate:
            self.get_logger().info(f'başlangıç düğümü {a} {self.nodes[a]}')
            if not self.wait_action(self.nav_client, 'navigate_to_pose'):
                return False
            if not self.goto_pose(*self.nodes[a]):
                return False
        path, ids = self.plan_route_leg(a, b)
        if path is None or len(path.poses) < 2:
            self.get_logger().error(f'rota yolu üretilemedi: {a}->{b}')
            return False
        if do_smooth:
            path = self.smooth(path)
        self.orient_path(path)
        ok = self.follow(path)
        if ok:
            self.get_logger().info(f'leg {a}->{b}: OK (kesintisiz)')
            return True
        # Engelde: rotanın sıradaki düğümünü hedefle
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().error('recovery: robot pozu yok')
            return False
        def dist(nid):
            nx, ny = self.nodes[nid]
            return math.hypot(nx - pose[0], ny - pose[1])
        k = min(range(len(ids)), key=lambda i: dist(ids[i]))
        target = ids[min(k + 1, len(ids) - 1)]
        if target == a and len(ids) > 1:
            target = ids[1]
        self.get_logger().warn(
            f'leg {a}->{b}: engel/abort; sıradaki rota düğümü '
            f'{target} hedefleniyor')
        if not self.recover_leg(target, do_smooth=do_smooth):
            return False
        if target == b:
            return True
        return self.run_continuous(
            target, b, do_smooth=do_smooth, navigate=False)

    def run_node_leg(self, a, b, do_smooth=True, navigate=False):
        """Tek grafik kenarı: a düğümünden b düğümüne planla/takip et."""
        if navigate:
            self.get_logger().info(
                f'başlangıç düğümü {a} {self.nodes[a]}')
            if not self.wait_action(self.nav_client, 'navigate_to_pose'):
                return False
            if not self.goto_pose(*self.nodes[a]):
                return False
        path = self.plan_path(self.nodes[a], self.nodes[b])
        ok = False
        if path is not None:
            if do_smooth:
                path = self.smooth(path)
            ok = self.follow(path)
        if not ok:
            self.get_logger().warn(
                f'leg {a}->{b}: engel/abort; en yakın rota düğümü {b} '
                'hedeflenerek recovery')
            ok = self.recover_leg(b, do_smooth=do_smooth)
        self.get_logger().info(
            f'leg {a}->{b}: {"OK" if ok else "FAIL"}')
        return ok

    def run_leg(self, start_id, goal_id, do_smooth=True, navigate=False):
        if navigate:
            self.get_logger().info(
                f'başlangıç düğümü {start_id} {self.nodes[start_id]}')
            if not self.wait_action(self.nav_client, 'navigate_to_pose'):
                return False
            if not self.goto_pose(*self.nodes[start_id]):
                return False
        path, _ids = self.plan_route_leg(start_id, goal_id)
        if path is None:
            self.get_logger().error(
                f'hibrit rota üretilemedi: {start_id} -> {goal_id}')
            return False
        if do_smooth:
            path = self.smooth(path)
        ok = self.follow(path)
        if not ok:
            self.get_logger().warn(
                f'leg {start_id}->{goal_id}: engel/abort; recovery başlıyor')
            ok = self.recover_leg(goal_id, do_smooth=do_smooth)
        self.get_logger().info(
            f'leg {start_id}->{goal_id}: {"OK" if ok else "FAIL"}')
        return ok

    def run(self, start_id, goal_id, do_smooth=True, loop=1, pause=0.0):
        if start_id not in self.nodes or goal_id not in self.nodes:
            self.get_logger().error(
                f'düğüm yok: {start_id} veya {goal_id}; '
                f'mevcut: {sorted(self.nodes)}')
            return False
        if start_id == goal_id:
            self.get_logger().error('başlangıç ve hedef aynı')
            return False
        routes = [(start_id, goal_id)]
        routes.append((goal_id, start_id))
        if loop == 0:
            self.get_logger().info('döngü: sonsuz (Ctrl+C ile durdur)')
        else:
            self.get_logger().info(
                f'döngü: {loop} tur (gidiş-dönüş, kesintisiz yol)')
        cycle = 0
        try:
            while rclpy.ok():
                cycle += 1
                for idx, (a, b) in enumerate(routes):
                    if not rclpy.ok():
                        return False
                    nav = (cycle == 1 and idx == 0)
                    ok = self.run_continuous(
                        a, b, do_smooth=do_smooth, navigate=nav)
                    if not ok:
                        return False
                    if pause > 0.0:
                        time.sleep(float(pause))
                if loop != 0 and cycle >= loop:
                    break
        finally:
            self.cancel_route()
            self.cancel_follow()
            self.set_speed_limit(0.0)
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--start-id', type=int, default=0)
    ap.add_argument('--goal-id', type=int, default=5)
    ap.add_argument('--graph', default=None)
    ap.add_argument('--real', action='store_true')
    ap.add_argument('--no-smooth', action='store_true')
    ap.add_argument('--loop', type=int, default=1,
                    help='tur sayısı; 0 = sonsuz')
    ap.add_argument('--pause', type=float, default=0.0,
                    help='bacaklar arası bekleme (s)')
    args = ap.parse_args()

    graph = args.graph
    if graph is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            graph = os.path.join(
                get_package_share_directory('ctbot'), 'routes',
                'active.geojson')
        except Exception:
            graph = os.path.join(os.path.dirname(__file__), '..', 'routes',
                                 'active.geojson')
    graph = os.path.abspath(graph)
    if not os.path.isfile(graph):
        print(f'grafik yok: {graph}', file=sys.stderr)
        return 1

    rclpy.init()
    node = RouteRunner(graph, use_sim=not args.real)

    def _stop(signum, frame):
        node.cancel_route()
        node.cancel_follow()
        node.set_speed_limit(0.0)
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        ok = node.run(args.start_id, args.goal_id,
                      do_smooth=not args.no_smooth,
                      loop=args.loop, pause=args.pause)
        print('SONUÇ:', 'BAŞARILI' if ok else 'BAŞARISIZ')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())
