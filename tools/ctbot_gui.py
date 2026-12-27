#!/usr/bin/env python3
"""CTBOT Kontrol Paneli — sade PyQt5 + rclpy.

Harita/robot takibi RViz'de yapılır. Bu panel yalnızca komut, log ve
parametre işlerine odaklanır:
  - Keşif başlat/durdur (otomatik başlatmaz; dışarıdan geleni de durdurur)
  - Waypoint / initialpose (sayısal giriş; RViz'de tıklama da kullanılabilir)
  - Hedef iptal, eve dön, 0,5 m geri
  - Teleop (buton + WASD), Nav2 kontrolcüsünü durdur/başlat
  - Harita kaydet/yükle, global lokalizasyon
  - Canlı parametre + YAML/launch düzenleme
  - /rosout ve süreç logları

Kullanım:
  cd ctbot-open
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  python3 tools/ctbot_gui.py            # sim
  python3 tools/ctbot_gui.py --real     # gerçek robot
"""
import argparse
import glob
import math
import os
import queue
from collections import deque
import shutil
import signal
import subprocess
import threading
import time

import yaml

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

import tf2_ros

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PointStamped, PoseStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from nav2_msgs.action import (NavigateToPose, BackUp, FollowPath,
                              ComputePathToPose, SmoothPath)
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import LoadMap, SetRouteGraph
try:
    from ctbot_interfaces.action import StartRoute
except ImportError:  # eski build: mission BT henüz derlenmemiş
    StartRoute = None
from visualization_msgs.msg import (InteractiveMarker,
                                    InteractiveMarkerControl,
                                    InteractiveMarkerFeedback,
                                    Marker as VizMarker)
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from rcl_interfaces.msg import Log as RosLog
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from PyQt5.QtCore import Qt, QTimer, QEvent
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                             QGraphicsDropShadowEffect,
                             QHBoxLayout, QGridLayout, QLabel, QPushButton,
                             QComboBox, QCheckBox, QSpinBox, QDoubleSpinBox,
                             QTabWidget, QTableWidget, QTableWidgetItem,
                             QPlainTextEdit, QLineEdit, QFileDialog,
                             QMessageBox, QGroupBox, QToolBar, QAction,
                             QAbstractSpinBox, QAbstractItemView,
                             QDialog, QTextBrowser)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, 'src', 'ctbot')
MAPS = os.path.join(PKG, 'maps')
AUTO_ROUTE = os.path.join(ROOT, 'routes', 'last_route.yaml')

CONFIG_FILES = [
    ('Nav2', os.path.join(PKG, 'config', 'nav2_params.yaml')),
    ('SLAM', os.path.join(PKG, 'config', 'slam.yaml')),
    ('AMCL', os.path.join(PKG, 'config', 'amcl.yaml')),
    ('Keşif launch', os.path.join(PKG, 'launch', 'explore.launch.py')),
    ('Navigasyon launch', os.path.join(PKG, 'launch', 'navigation.launch.py')),
]

LEVEL_COLOR = {10: '#8a8a8a', 20: '#d0d0d0', 30: '#e0b050',
               40: '#e06060', 50: '#ff4040'}

# 3S LiPo: hücre 3.4–4.2 V (10.2–12.6 V); firmware /battery'de
# percentage yayınlar, topic yoksa/geçersizse GUI bu aralıktan hesaplar.
BATTERY_FULL_V = 12.6
BATTERY_EMPTY_V = 10.2

# Gerçek robot Nav2 süreçleri (yeniden başlatmada durdurulacak).
NAV2_PROC_PATTERNS = (
    'ros2 launch ctbot navigation.launch.py',
    'nav2_controller/controller_server',
    'nav2_planner/planner_server',
    'nav2_smoother/smoother_server',
    'nav2_behaviors/behavior_server',
    'nav2_bt_navigator/bt_navigator',
    'nav2_waypoint_follower/waypoint_follower',
    'nav2_lifecycle_manager/lifecycle_manager',
    'ctbot_mission_bt/mission_bt_node',
    'ctbot/safety_watchdog.py',
)

# Gerçek modda Durdur/başlat geçişinde durdurulacak PC tarafı süreçler.
REAL_STACK_PATTERNS = NAV2_PROC_PATTERNS + (
    'ros2 launch slam_toolbox online_async_launch.py',
    'slam_toolbox/async_slam_toolbox_node',
    'ros2 launch ctbot localization.launch.py',
    'nav2_map_server/map_server',
    'nav2_amcl/amcl',
    'frontier_explorer.py',
    'global_localizer.py',
)

EXPLORE_HELP = '''
<h2>Keşif parametreleri</h2>
<p><b>min_frontier_size</b> — Bir frontier kümesinin kabul edilmesi için
gereken en küçük alan (m²). 0 = bu boyut filtresi kapalı; küçük kümeler
<code>min_useful_gain</code> ile elenir.</p>
<p><b>min_unknown_area</b> — Frontier’ın arkasındaki bilinmeyen bölgenin en
küçük alanı (m²). Bunun altındaki delikler lidar kırıntısı sayılır ve hedef
olmaz.</p>
<p><b>min_useful_gain</b> — Oda/kapı olmayan bir frontier için en küçük
kazanç (m²). Altındaki hedefler kovalanmaz; duvar dibindeki kırıntıları
engeller.</p>
<p><b>min_gain_per_m</b> — Kazanç / yol oranı eşiği (m²/m). Uzaktaki küçük
kazançları eler. Örn. 0,02 → 6 m uzaktaki hedef en az ~0,12 m² olmalı.</p>
<p><b>big_unknown_area</b> — Arkasındaki bilinmeyen alan bu değerden büyükse
“oda/kapı” sayılır (m²). Küçük frontier kazancı ve yüksek cost’a rağmen hedef
kabul edilir.</p>
<p><b>standoff</b> — Hedef, frontier’dan bu kadar geriye çekilir (m). Duvara
fazla yaklaşmayı önler; büyük değer kapıyı görmeyi kolaylaştırır.</p>
<p><b>min_goal_distance</b> — Bir frontier’ın hedef olması için robottan en az
bu kadar uzak olması (m). Çok yakın hedefleri eler.</p>
<p><b>hard_give_up</b> — Aday frontier kalmadığında bu süre (s) sonunda keşif
biter/eve döner. Kapsama kapısına takılıp sonsuz beklemeyi önler.</p>
<p><b>gain_weight</b> — Skorda kazancın ağırlığı: 1 m² kazanç bu kadar metre
yola bedel sayılır. Büyük değer büyük alanları tercih eder.</p>
<p><b>Bitince eve dön</b> — Keşif bitince (veya hard give-up) başlangıç
noktasına döner.</p>
<p><b>Kapıya yaklaşma</b> — Kapıdan görünen ama boş hücreleri erişilemeyen
odalarda (ör. C odası) en yakın erişilebilir hücreye, yani kapı önüne hedef
üretir. Robot kapıyı görünce eşik haritalanır ve oda keşfedilir.</p>
<p style="color:#888">Değişiklikler bir sonraki <b>Başlat</b>’ta geçerli.</p>
'''

# ---- Tasarim token'lari: tum renkler tek yerde ----
THEME = {
    'canvas':  '#0C0E10',   # pencere zemini - koyu (tam siyah degil)
    'surface': '#15181D',   # kart / secili sekme yuzeyi
    'input':   '#101317',   # metin alanlari
    'button':  '#1E2329',
    'hover':   '#262C34',
    'border':  '#232830',
    'text':    '#E8E8EA',
    'muted':   '#8A93A0',
    'accent':  '#F97316',   # canli turuncu: secili vurgu, odak, secim
    'on_accent': '#0C0E10', # turuncu uzerinde koyu yazi
    'success': '#10B981',
    'danger':  '#EF4444',
}

STYLE = f"""
QWidget {{ background: {THEME['canvas']}; color: {THEME['text']}; font-size: 14px; }}
QTabWidget::pane {{ border: 1px solid {THEME['border']}; border-radius: 10px; top: -1px; }}
QTabBar {{ background: transparent; }}
QTabBar::tab {{
    background: transparent; color: {THEME['muted']};
    padding: 9px 22px; margin-right: 2px;
    border-top-left-radius: 8px; border-top-right-radius: 8px;
    border-bottom: 2px solid transparent;
}}
QTabBar::tab:hover {{ color: {THEME['text']}; }}
QTabBar::tab:selected {{
    background: {THEME['surface']}; color: {THEME['text']};
    border-bottom: 2px solid {THEME['accent']};
}}
QGroupBox {{
    background: {THEME['surface']};
    border: 1px solid {THEME['border']}; border-radius: 10px;
    margin-top: 16px; padding: 14px 12px 12px 12px;
}}
QGroupBox::title {{
    subcontrol-origin: padding; left: 12px; top: 0px; padding: 0 6px;
    color: {THEME['muted']}; font-weight: 600;
}}
QPushButton {{
    background: {THEME['button']}; border: 1px solid #2C333C;
    border-radius: 9px; padding: 7px 14px; min-height: 26px;
    font-weight: 600;
}}
QPushButton:hover {{ background: {THEME['hover']}; border: 1px solid #3A434E; }}
QPushButton:pressed {{ background: {THEME['accent']}; color: {THEME['on_accent']}; }}
QPushButton:disabled {{ color: #565D68; background: {THEME['canvas']}; }}
QPushButton[cls="primary"] {{
    background: #175E3D; border: 1px solid #2E8B5F; color: #EAF9F1;
}}
QPushButton[cls="primary"]:hover {{
    background: #1E7A4E; border: 1px solid #23C486;
}}
QPushButton[cls="primary"]:pressed {{
    background: {THEME['success']}; color: {THEME['on_accent']};
}}
QPushButton[cls="danger"] {{
    background: #6E2424; border: 1px solid #A04040; color: #FBEBEB;
}}
QPushButton[cls="danger"]:hover {{
    background: #7E2E2E; border: 1px solid #C95050;
}}
QPushButton[cls="danger"]:pressed {{
    background: {THEME['danger']}; color: {THEME['on_accent']};
}}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit,
QTableWidget {{
    background: {THEME['input']}; border: 1px solid {THEME['border']};
    border-radius: 7px; padding: 5px; min-height: 24px;
    selection-background-color: {THEME['accent']};
    selection-color: {THEME['on_accent']};
}}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus,
QDoubleSpinBox:focus, QPlainTextEdit:focus, QTableWidget:focus {{
    border: 1px solid {THEME['accent']}; background: #13161B;
}}
QTableWidget {{ gridline-color: {THEME['border']}; }}
QHeaderView::section {{
    background: {THEME['surface']}; border: none;
    border-bottom: 1px solid {THEME['border']}; padding: 5px;
    color: {THEME['muted']};
}}
QPlainTextEdit {{ font-family: 'Monospace'; }}
QStatusBar {{
    background: #101318;
    border-top: 1px solid rgba(249,115,22,0.35); color: #C8CCD4;
}}
QStatusBar QLabel {{
    background: #171B21; border: 1px solid {THEME['border']};
    border-radius: 9px; padding: 3px 10px; margin: 2px 4px 2px 0;
    color: #C8CCD4;
    font-family: 'Monospace'; font-size: 13px;
}}
QScrollBar:vertical {{ background: {THEME['canvas']}; width: 9px; }}
QScrollBar::handle:vertical {{
    background: #343A44; border-radius: 4px; min-height: 30px;
}}
QScrollBar::handle:vertical:hover {{ background: #444A54; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; width: 0; }}
QScrollBar:horizontal {{ background: {THEME['canvas']}; height: 9px; }}
QScrollBar::handle:horizontal {{
    background: #343A44; border-radius: 4px; min-width: 30px;
}}
"""


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ============================================================ süreç
class Proc:
    def __init__(self, name, cmd, cwd, q):
        self.name = name
        self.q = q
        self.p = None
        try:
            self.p = subprocess.Popen(
                cmd, cwd=cwd, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, bufsize=1,
                start_new_session=True)
            threading.Thread(target=self._read, daemon=True).start()
        except Exception as e:
            q.put((name, f'BAŞLATILAMADI: {e}'))

    def _read(self):
        try:
            for line in self.p.stdout:
                self.q.put((self.name, line.rstrip()))
        except Exception:
            pass

    def alive(self):
        return self.p is not None and self.p.poll() is None

    def stop(self, wait=3.0):
        if not self.alive():
            return
        try:
            os.killpg(os.getpgid(self.p.pid), signal.SIGINT)
        except Exception:
            pass
        try:
            self.p.wait(timeout=wait)
        except Exception:
            try:
                os.killpg(os.getpgid(self.p.pid), signal.SIGKILL)
            except Exception:
                pass


# ============================================================ ROS
class Bridge(Node):
    def __init__(self, use_sim=True):
        super().__init__(
            'ctbot_gui',
            parameter_overrides=[Parameter('use_sim_time', value=use_sim)])
        self.ui = None
        self.map_msg = None
        self.costmap = None
        self.robot = None
        self.amcl = None
        self.last_feedback = None
        self.goal_active = False
        self.goal_handle = None
        # deque(maxlen): log selinde RAM sabit kalir (eski bloklar duser)
        self.log_q = deque(maxlen=2000)

        self.scan_count = 0
        self.scan_hz = 0.0
        self._scan_t0 = time.time()
        self.clock_seen = False
        self._clock_t = 0.0
        self.battery = None
        self.battery_t = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 self.costmap_cb, map_qos)
        self.create_subscription(String, '/explore/status', self.status_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.amcl_cb, 10)
        self.create_subscription(RosLog, '/rosout', self.rosout_cb, 100)
        self.create_subscription(Clock, '/clock', self.clock_cb, 10)
        self.create_subscription(BatteryState, '/battery',
                                 self.battery_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.route_pub = self.create_publisher(
            RosPath, '/route/path',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Takip edilen yolu panelde tut ve kalıcı (latched) yayınla:
        # runner çıktıktan sonra da RViz'de görünür kalır.
        self.executed_pub = self.create_publisher(
            RosPath, '/route/executed_path',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            RosPath, '/route/path', self.executed_path_cb,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped,
                                              '/initialpose', 10)
        self.nav_client = ActionClient(self, NavigateToPose,
                                       'navigate_to_pose')
        self.follow_client = ActionClient(self, FollowPath, 'follow_path')
        self.plan_client = ActionClient(self, ComputePathToPose,
                                        'compute_path_to_pose')
        self.smooth_client = ActionClient(self, SmoothPath, 'smooth_path')
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.last_follow_error = ''
        self.mission_client = (
            ActionClient(self, StartRoute, 'start_route')
            if StartRoute is not None else None)
        self.mission_handle = None
        self.mission_active = False
        self.backup_client = ActionClient(self, BackUp, 'backup')
        self.cancel_cli = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.load_map_cli = self.create_client(LoadMap,
                                               '/map_server/load_map')
        self.graph_cli = self.create_client(SetRouteGraph,
                                            '/route_server/set_route_graph')
        self.trigger_cli = self.create_client(Trigger, '/global_localize')
        self.change_state_cli = self.create_client(
            ChangeState, '/controller_server/change_state')

        self._param_clients = {}
        self._goal_done_cb = None
        self._follow_done_cb = None
        self.follow_active = False
        self.follow_handle = None

    def log(self, text):
        self.log_q.append(('gui', text))

    def map_cb(self, msg):
        self.map_msg = msg
        if self.ui:
            self.ui.on_map(msg)

    def costmap_cb(self, msg):
        self.costmap = msg

    def status_cb(self, msg):
        if self.ui:
            self.ui.on_explore_status(msg.data)

    def scan_cb(self, msg):
        self.scan_count += 1

    def amcl_cb(self, msg):
        p = msg.pose.pose
        self.amcl = (p.position.x, p.position.y, quat_to_yaw(p.orientation))
        if self.ui:
            self.ui.on_amcl(self.amcl)

    def rosout_cb(self, msg):
        if msg.name == 'ctbot_gui':
            return
        self.log_q.append(('rosout', (msg.level, msg.name, msg.msg)))

    def clock_cb(self, msg):
        self.clock_seen = True
        self._clock_t = time.time()

    def battery_cb(self, msg):
        self.battery = msg
        self.battery_t = time.time()

    def update_tf(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            tr = t.transform.translation
            self.robot = (tr.x, tr.y, quat_to_yaw(t.transform.rotation))
        except Exception:
            pass

    def update_rates(self):
        now = time.time()
        dt = now - self._scan_t0
        if dt >= 1.0:
            self.scan_hz = self.scan_count / dt
            self.scan_count = 0
            self._scan_t0 = now
        if self.clock_seen and now - self._clock_t > 2.0:
            self.clock_seen = False

    # ---------------- navigasyon
    def send_goal(self, x, y, yaw=0.0, done=None):
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            self.log('navigate_to_pose yok (Nav2 aktif mi?)')
            return False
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
        self._goal_done_cb = done
        self.goal_active = True
        fut = self.nav_client.send_goal_async(goal,
                                              feedback_callback=self._feedback)
        fut.add_done_callback(self._goal_response)
        self.log(f'Hedef: ({x:.2f}, {y:.2f}, yaw={yaw:.2f})')
        return True

    def _feedback(self, msg):
        self.last_feedback = msg.feedback
        if self.ui:
            self.ui.on_feedback(msg.feedback)

    def _goal_response(self, fut):
        try:
            gh = fut.result()
        except Exception as e:
            self.log(f'Hedef yanıtı hatası: {e}')
            self.goal_active = False
            return
        if not gh.accepted:
            self.log('Hedef REDDEDİLDİ')
            self.goal_active = False
            self._finish_goal(False)
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self._goal_result)

    def _goal_result(self, fut):
        try:
            status = fut.result().status
        except Exception as e:
            self.log(f'Hedef sonucu hatası: {e}')
            status = GoalStatus.STATUS_ABORTED
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                 GoalStatus.STATUS_ABORTED: 'ABORTED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED'}
        self.log(f'Hedef sonucu: {names.get(status, status)}')
        self.goal_active = False
        self.goal_handle = None
        self._finish_goal(status == GoalStatus.STATUS_SUCCEEDED)

    def _finish_goal(self, ok):
        cb = self._goal_done_cb
        self._goal_done_cb = None
        if cb:
            cb(ok)
        if self.ui:
            self.ui.on_goal_done(ok)

    # ---------------- rota görevi (mission BT / StartRoute action)
    def start_mission(self, start, goal, loop, pause=0.0, navigate=True,
                      waypoints_file=''):
        if self.mission_client is None:
            self.log('StartRoute yok: ctbot_interfaces derlenmemiş')
            return False
        if not self.mission_client.wait_for_server(timeout_sec=0.5):
            self.log('start_route action yok (mission BT aktif mi?)')
            return False
        g = StartRoute.Goal()
        g.start_id = int(start)
        g.goal_id = int(goal)
        g.loop = int(loop)
        g.pause = float(pause)
        g.navigate_to_start = bool(navigate)
        g.waypoints_file = str(waypoints_file or '')
        self.mission_active = True
        fut = self.mission_client.send_goal_async(
            g, feedback_callback=self._mission_feedback)
        fut.add_done_callback(self._mission_response)
        self.log(f'Mission BT: {start} -> {goal} (loop={loop}, pause={pause}, '
                 f'waypoints={waypoints_file or "<varsayılan>"})')
        return True

    def _mission_feedback(self, msg):
        if self.ui:
            self.ui.on_mission_feedback(msg.feedback)

    def _mission_response(self, fut):
        try:
            gh = fut.result()
        except Exception as e:
            self.log(f'Mission BT yanıt hatası: {e}')
            self.mission_active = False
            if self.ui:
                self.ui.on_mission_done(False, f'yanıt: {e}')
            return
        if not gh.accepted:
            self.log('Mission BT hedefi REDDEDİLDİ')
            self.mission_active = False
            if self.ui:
                self.ui.on_mission_done(False, 'reddedildi')
            return
        self.mission_handle = gh
        gh.get_result_async().add_done_callback(self._mission_result)

    def _mission_result(self, fut):
        try:
            wrapped = fut.result()
            status = wrapped.status
            result = wrapped.result
        except Exception as e:
            self.log(f'Mission BT sonuç hatası: {e}')
            status = GoalStatus.STATUS_ABORTED
            result = None
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                 GoalStatus.STATUS_ABORTED: 'ABORTED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED'}
        ok = status == GoalStatus.STATUS_SUCCEEDED
        msg = getattr(result, 'message', '') if result is not None else ''
        self.log(f'Mission BT sonucu: {names.get(status, status)} {msg}')
        self.mission_active = False
        self.mission_handle = None
        if self.ui:
            self.ui.on_mission_done(ok, msg)

    def stop_mission(self):
        if self.mission_handle is not None:
            self.mission_handle.cancel_goal_async()
            self.log('Mission BT iptal istendi')
        else:
            self.log('Aktif mission yok')

    def clicked_cb(self, msg):
        if self.ui:
            self.ui.on_clicked_point(msg)

    # ---------------- rota: planlama / engel / sürükleme
    def plan_leg(self, start, goal, done):
        """İki nokta arasında Nav2 planlayıcısından yol iste (asenkron)."""
        if not self.plan_client.wait_for_server(timeout_sec=1.0):
            self.log('compute_path_to_pose yok (planlayıcı aktif mi?)')
            done(False, None)
            return
        g = ComputePathToPose.Goal()
        now = self.get_clock().now().to_msg()
        for ps, (x, y) in ((g.start, start), (g.goal, goal)):
            ps.header.frame_id = 'map'
            ps.header.stamp = now
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
        g.planner_id = 'GridBased'
        g.use_start = True
        fut = self.plan_client.send_goal_async(g)
        fut.add_done_callback(lambda f: self._plan_accepted(f, done))

    def _plan_accepted(self, fut, done):
        try:
            gh = fut.result()
        except Exception as e:
            self.log(f'plan yanıtı: {e}')
            done(False, None)
            return
        if not gh.accepted:
            self.log('plan REDDEDİLDİ')
            done(False, None)
            return
        gh.get_result_async().add_done_callback(
            lambda f: self._plan_result(f, done))

    def _plan_result(self, fut, done):
        try:
            path = fut.result().result.path
        except Exception as e:
            self.log(f'plan sonucu: {e}')
            done(False, None)
            return
        done(len(path.poses) > 0, path)

    def smooth_path(self, path, done):
        """Nav2 smoother ile yolu düzelt + çarpışma kontrolü (asenkron)."""
        if not self.smooth_client.wait_for_server(timeout_sec=0.4):
            self.log('smooth_path yok (smoother_server kapalı)')
            done(False, path, 'smoother yok')
            return
        g = SmoothPath.Goal()
        g.path = path
        g.smoother_id = 'simple_smoother'
        g.max_smoothing_duration = Duration(sec=2, nanosec=0)
        g.check_for_collisions = True
        fut = self.smooth_client.send_goal_async(g)
        fut.add_done_callback(lambda f: self._smooth_accepted(f, path, done))

    def _smooth_accepted(self, fut, orig, done):
        try:
            gh = fut.result()
        except Exception as e:
            self.log(f'smooth yanıtı: {e}')
            done(False, orig, f'yanıt: {e}')
            return
        if not gh.accepted:
            self.log('smooth_path REDDEDİLDİ')
            done(False, orig, 'reddedildi')
            return
        gh.get_result_async().add_done_callback(
            lambda f: self._smooth_result(f, orig, done))

    def _smooth_result(self, fut, orig, done):
        names = {0: 'NONE', 500: 'UNKNOWN', 501: 'INVALID_SMOOTHER',
                 502: 'TIMEOUT', 503: 'SMOOTHED_PATH_IN_COLLISION',
                 504: 'FAILED_TO_SMOOTH_PATH', 505: 'INVALID_PATH'}
        try:
            res = fut.result().result
        except Exception as e:
            self.log(f'smooth sonucu: {e}')
            done(False, orig, f'sonuç: {e}')
            return
        ok = (getattr(res, 'error_code', 0) == 0
              and getattr(res, 'was_completed', False)
              and len(res.path.poses) > 1)
        if ok:
            self.log(f'SmoothPath: {len(res.path.poses)} nokta')
            done(True, res.path, '')
            return
        why = names.get(getattr(res, 'error_code', -1),
                        str(getattr(res, 'error_code', '?')))
        self.log(f'SmoothPath başarısız: {why} {res.error_msg}')
        done(False, orig, why)

    def set_speed_limit(self, speed):
        """RPP için mutlak hız limiti; 0.0 = varsayılana dön."""
        m = SpeedLimit()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.percentage = False
        m.speed_limit = float(speed)
        self.speed_pub.publish(m)
        self.log(f'speed_limit = {speed:.2f} m/s')

    def path_collision(self, path, thresh=99):
        """Rota hücrelerinden biri costmap'te doluysa ilk çarpışmayı döndür."""
        cm = self.costmap
        if cm is None or not path.poses:
            return None
        res = cm.info.resolution
        ox = cm.info.origin.position.x
        oy = cm.info.origin.position.y
        w, h = cm.info.width, cm.info.height
        data = cm.data
        for ps in path.poses:
            cx = int((ps.pose.position.x - ox) / res)
            cy = int((ps.pose.position.y - oy) / res)
            if cx < 0 or cy < 0 or cx >= w or cy >= h:
                return (ps.pose.position.x, ps.pose.position.y)
            if data[cy * w + cx] >= thresh:
                return (ps.pose.position.x, ps.pose.position.y)
        return None

    def set_route_markers(self, seg_index, points):
        """RViz'de seçili segmentin kontrol noktalarını sürüklenebilir yap."""
        srv = self.marker_server
        try:
            srv.clear()
        except Exception:
            pass
        for i, (x, y) in enumerate(points):
            mk = InteractiveMarker()
            mk.header.frame_id = 'map'
            mk.pose.position.x = float(x)
            mk.pose.position.y = float(y)
            mk.pose.position.z = 0.02
            mk.pose.orientation.w = 1.0
            mk.scale = 0.45
            mk.name = f's{seg_index}p{i}'
            mk.description = f'{seg_index + 1}.{i + 1}'
            ctrl = InteractiveMarkerControl()
            ctrl.name = 'hareket'
            ctrl.interaction_mode = InteractiveMarkerControl.MOVE_PLANE
            ctrl.orientation.w = 1.0
            ctrl.always_visible = True
            # Büyük, kolay tutulabilir küre + altında ince halka
            vis = VizMarker()
            vis.type = VizMarker.SPHERE
            vis.scale.x = vis.scale.y = vis.scale.z = 0.26
            vis.color.r = 0.85
            vis.color.g = 0.15
            vis.color.b = 1.0
            vis.color.a = 0.95
            ctrl.markers.append(vis)
            ring = VizMarker()
            ring.type = VizMarker.CYLINDER
            ring.scale.x = ring.scale.y = 0.42
            ring.scale.z = 0.02
            ring.pose.position.z = -0.06
            ring.color.r = 1.0
            ring.color.g = 0.6
            ring.color.b = 0.1
            ring.color.a = 0.8
            ctrl.markers.append(ring)
            # Geniş, yarı saydam disk: tıklama alanını büyütür
            disc = VizMarker()
            disc.type = VizMarker.CYLINDER
            disc.scale.x = disc.scale.y = 0.75
            disc.scale.z = 0.004
            disc.pose.position.z = -0.05
            disc.color.r = 0.75
            disc.color.g = 0.15
            disc.color.b = 1.0
            disc.color.a = 0.22
            ctrl.markers.append(disc)
            txt = VizMarker()
            txt.type = VizMarker.TEXT_VIEW_FACING
            txt.pose.position.z = 0.32
            txt.scale.z = 0.24
            txt.color.r = 0.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.text = f'{i + 1}'
            ctrl.markers.append(txt)
            mk.controls.append(ctrl)
            srv.insert(mk, feedback_callback=self._route_marker_cb)
        # Yay tutamaçları: iki kontrol noktasının ortasında, sürükleyince
        # araya yeni bir via noktası eklenir.
        for i in range(len(points) - 1):
            # Catmull-Rom eğrisinin tam ortası (kiriş ortası değil)
            p0 = points[max(i - 1, 0)]
            p1, p2 = points[i], points[i + 1]
            p3 = points[min(i + 2, len(points) - 1)]
            tt = 0.5
            tt2, tt3 = tt * tt, tt * tt * tt
            mx = 0.5 * (2 * p1[0] + (-p0[0] + p2[0]) * tt
                        + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * tt2
                        + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * tt3)
            my = 0.5 * (2 * p1[1] + (-p0[1] + p2[1]) * tt
                        + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * tt2
                        + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * tt3)
            mk = InteractiveMarker()
            mk.header.frame_id = 'map'
            mk.pose.position.x = float(mx)
            mk.pose.position.y = float(my)
            mk.pose.position.z = 0.01
            mk.pose.orientation.w = 1.0
            mk.scale = 0.35
            mk.name = f's{seg_index}m{i}'
            mk.description = f'{seg_index + 1}.{i + 1}-{i + 2} yay'
            ctrl = InteractiveMarkerControl()
            ctrl.name = 'yay'
            ctrl.interaction_mode = InteractiveMarkerControl.MOVE_PLANE
            ctrl.orientation.w = 1.0
            ctrl.always_visible = True
            vis = VizMarker()
            vis.type = VizMarker.SPHERE
            vis.scale.x = vis.scale.y = vis.scale.z = 0.17
            vis.color.r = 0.0
            vis.color.g = 0.9
            vis.color.b = 0.9
            vis.color.a = 0.95
            ctrl.markers.append(vis)
            ring = VizMarker()
            ring.type = VizMarker.CYLINDER
            ring.scale.x = ring.scale.y = 0.30
            ring.scale.z = 0.015
            ring.pose.position.z = -0.02
            ring.color.r = 0.0
            ring.color.g = 0.6
            ring.color.b = 0.6
            ring.color.a = 0.7
            ctrl.markers.append(ring)
            disc = VizMarker()
            disc.type = VizMarker.CYLINDER
            disc.scale.x = disc.scale.y = 0.55
            disc.scale.z = 0.004
            disc.pose.position.z = -0.015
            disc.color.r = 0.0
            disc.color.g = 0.9
            disc.color.b = 0.9
            disc.color.a = 0.18
            ctrl.markers.append(disc)
            mk.controls.append(ctrl)
            srv.insert(mk, feedback_callback=self._route_marker_cb)
        srv.applyChanges()

    def _route_marker_cb(self, fb):
        name = fb.marker_name
        if not name.startswith('s'):
            return
        body = name[1:]
        kind = None
        idx = -1
        try:
            if 'p' in body:
                seg_s, rest = body.split('p', 1)
                kind = 'point'
            elif 'm' in body:
                seg_s, rest = body.split('m', 1)
                kind = 'edge'
            else:
                return
            seg_i, idx = int(seg_s), int(rest)
        except Exception:
            return
        if self.ui:
            if kind == 'point':
                self.ui.on_route_marker(fb.event_type, seg_i, idx,
                                        float(fb.pose.position.x),
                                        float(fb.pose.position.y))
                # Nokta marker'ının sunucu pozunu senkronla
                try:
                    self.marker_server.setPose(name, fb.pose)
                    self.marker_server.applyChanges()
                except Exception:
                    pass
            else:
                # Yay tutamacı: bırakınca UI markerları yeniden kurar;
                # eski pozu geri yazma.
                self.ui.on_route_edge(fb.event_type, seg_i, idx,
                                      float(fb.pose.position.x),
                                      float(fb.pose.position.y))

    def send_follow_path(self, path, done=None):
        if not self.follow_client.wait_for_server(timeout_sec=0.5):
            self.log('follow_path yok (Nav2 controller aktif mi?)')
            return False
        # Gönderim anında damgayı tazele: uzun NavigateToPose/duraklama
        # sonrası eski path "transform data too old" ile abort ediyor.
        now = self.get_clock().now().to_msg()
        path.header.stamp = now
        for ps in path.poses:
            ps.header.stamp = now
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        goal.progress_checker_id = 'progress_checker'
        self._follow_done_cb = done
        self.follow_active = True
        fut = self.follow_client.send_goal_async(
            goal, feedback_callback=self._follow_feedback)
        fut.add_done_callback(self._follow_response)
        self.log(f'FollowPath: {len(path.poses)} nokta')
        return True

    def _follow_feedback(self, msg):
        if self.ui:
            self.ui.on_follow_feedback(msg.feedback)

    def _follow_response(self, fut):
        try:
            gh = fut.result()
        except Exception as e:
            self.log(f'FollowPath yanıt hatası: {e}')
            self.follow_active = False
            self._finish_follow(False)
            return
        if not gh.accepted:
            self.log('FollowPath REDDEDİLDİ')
            self.follow_active = False
            self._finish_follow(False)
            return
        self.follow_handle = gh
        gh.get_result_async().add_done_callback(self._follow_result)

    def _follow_result(self, fut):
        err_names = {0: 'NONE', 100: 'UNKNOWN', 101: 'INVALID_CONTROLLER',
                     102: 'TF_ERROR', 103: 'INVALID_PATH',
                     104: 'PATIENCE_EXCEEDED', 105: 'FAILED_TO_MAKE_PROGRESS',
                     106: 'NO_VALID_CONTROL', 107: 'CONTROLLER_TIMED_OUT'}
        try:
            resp = fut.result()
            status = resp.status
            code = getattr(resp.result, 'error_code', 0)
            emsg = getattr(resp.result, 'error_msg', '')
        except Exception as e:
            self.log(f'FollowPath sonuç hatası: {e}')
            status, code, emsg = GoalStatus.STATUS_ABORTED, -1, str(e)
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                 GoalStatus.STATUS_ABORTED: 'ABORTED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED'}
        detail = err_names.get(code, str(code))
        self.last_follow_error = (f'{detail}: {emsg}'.strip(': ')
                                  if code else '')
        self.log(f'FollowPath sonucu: {names.get(status, status)} '
                 f'(kod {code} {detail}) {emsg}')
        self.follow_active = False
        self.follow_handle = None
        self._finish_follow(status == GoalStatus.STATUS_SUCCEEDED)

    def _finish_follow(self, ok):
        cb = self._follow_done_cb
        self._follow_done_cb = None
        if cb:
            cb(ok)

    def cancel_follow(self):
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
        self.follow_active = False

    def executed_path_cb(self, msg):
        self.executed_pub.publish(msg)

    def reload_route_graph(self, path):
        if not self.graph_cli.wait_for_service(timeout_sec=0.5):
            self.log('route_server/set_route_graph yok')
            if self.ui:
                self.ui.on_graph_reloaded(False)
            return False
        req = SetRouteGraph.Request()
        req.graph_filepath = path
        fut = self.graph_cli.call_async(req)
        fut.add_done_callback(self._graph_reload_result)
        return True

    def _graph_reload_result(self, fut):
        try:
            ok = bool(fut.result().success)
        except Exception as e:
            self.log(f'rota grafiği yükleme hatası: {e}')
            ok = False
        self.log(f'rota grafiği yüklendi: {ok}')
        if self.ui:
            self.ui.on_graph_reloaded(ok)

    def cancel_all(self):
        if not self.cancel_cli.wait_for_service(timeout_sec=0.5):
            self.log('cancel_goal servisi yok')
            return
        self.cancel_cli.call_async(CancelGoal.Request())
        self.goal_active = False
        self.log('Hedefler iptal edildi')

    def backup(self):
        if not self.backup_client.wait_for_server(timeout_sec=0.5):
            self.log('backup action yok')
            return
        goal = BackUp.Goal()
        goal.target.x = -0.5
        goal.speed = 0.10
        goal.time_allowance = Duration(sec=10, nanosec=0)
        self.backup_client.send_goal_async(goal)
        self.log('0,5 m geri manevra')

    def initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25
        cov[35] = 0.0685
        msg.pose.covariance = cov
        self.init_pub.publish(msg)
        self.log(f'initialpose: ({x:.2f}, {y:.2f}, yaw={yaw:.2f})')

    def load_map(self, yaml_path):
        if not self.load_map_cli.wait_for_service(timeout_sec=0.5):
            self.log('map_server/load_map yok; bringup çalışıyor mu?')
            return False
        req = LoadMap.Request()
        req.map_url = 'file://' + os.path.abspath(yaml_path)
        fut = self.load_map_cli.call_async(req)
        fut.add_done_callback(
            lambda f: self.log(f'Harita yükleme: {f.result().result}'))
        return True

    def global_search(self):
        if not self.trigger_cli.wait_for_service(timeout_sec=0.5):
            self.log('global_localize yok; önce düğümü başlat')
            return
        fut = self.trigger_cli.call_async(Trigger.Request())
        fut.add_done_callback(
            lambda f: self.log(f'Global lokalizasyon: {f.result().message}'))

    def set_controller(self, active):
        if not self.change_state_cli.wait_for_service(timeout_sec=0.5):
            self.log('controller_server/change_state yok')
            return
        req = ChangeState.Request()
        req.transition.id = (Transition.TRANSITION_ACTIVATE if active
                             else Transition.TRANSITION_DEACTIVATE)
        fut = self.change_state_cli.call_async(req)
        fut.add_done_callback(
            lambda f: self.log(
                f'Kontrolcü {"aktif" if active else "durduruldu"}: '
                f'{f.result().success}'))

    # ---------------- parametre
    def set_param(self, node_name, name, value):
        c = self.param_client(node_name)
        try:
            fut = c.set_parameters([Parameter(name, value=value)])
        except Exception as e:
            self.log(f'param {name}: {e}')
            return False
        fut.add_done_callback(
            lambda f: self.log(
                f'param {name} = {value}: '
                f'{f.result().results[0].successful}'))
        return True

    def param_client(self, node_name):
        c = self._param_clients.get(node_name)
        if c is None:
            c = AsyncParameterClient(self, node_name)
            self._param_clients[node_name] = c
        return c

    def list_param_nodes(self):
        out = []
        for name, ns in self.get_node_names_and_namespaces():
            full = (ns.rstrip('/') + '/' + name).lstrip('/')
            if any(k in name for k in (
                    'controller_server', 'planner_server', 'amcl',
                    'slam_toolbox', 'frontier_explorer', 'behavior_server',
                    'bt_navigator', 'safety_watchdog', 'map_server',
                    'waypoint_follower', 'global_localizer')):
                out.append(full)
        return sorted(set(out))


# ============================================================ pencere
class MainWindow(QMainWindow):
    def __init__(self, node, sim=True, viz='rviz'):
        super().__init__()
        self.node = node
        self.sim = sim
        self.viz = viz
        self.lichtblick_started = False
        self._lb_status_t = 0.0
        self.btick_started = False
        self._btick_status_t = 0.0
        self.node.ui = self
        self.proc_q = queue.Queue()
        self.procs = {}
        self.launch_proc = None
        self.launch_name = ''
        self.stack_kind = ''
        self.stack_ready = False
        self.pending_explore = False
        self._stack_t = 0.0
        self.last_status = ''
        self.external_explorer = False
        self._nodes_t = 0.0
        self._last_nodes = []
        self._nav2_restarting = False
        self._nav2_apply_speed = False
        self.teleop = {'f': False, 'b': False, 'l': False, 'r': False}
        self.teleop_zero_sent = True
        self.shutting_down = False
        self.gp = None
        self._pg = None
        self.gp_name = ''
        self.gamepad_enabled = False
        self.route_segments = []
        self.route_running = False
        self.route_loop_i = 0
        self.route_seg_i = 0
        self.route_loop_n = 1
        self._route_table_fill = False
        self._route_pending_path = None
        self._route_pending_seg = None
        self._plan_token = 0
        self._route_ready = False
        self._route_loading = False

        self.setWindowTitle('CTBOT — Kontrol')
        self.resize(940, 700)
        self.setFocusPolicy(Qt.StrongFocus)
        self.build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)
        self.teleop_timer = QTimer(self)
        self.teleop_timer.timeout.connect(self.teleop_publish)
        self.teleop_timer.start(50)
        QTimer.singleShot(2500, self.refresh_param_nodes)
        QTimer.singleShot(3500, self.refresh_params)
        if not self.sim:
            QTimer.singleShot(600, self.start_real_bringup)

    # ------------------------------------------------------------ yardımcı
    def maps(self):
        return sorted(glob.glob(os.path.join(MAPS, '*.yaml')))

    def refresh_maps(self):
        current = self.cmb_map.currentData()
        self.cmb_map.blockSignals(True)
        self.cmb_map.clear()
        maps = self.maps()
        for mp in maps:
            self.cmb_map.addItem(os.path.basename(mp), mp)
        idx = self.cmb_map.findData(current) if current else -1
        if idx < 0 and maps:
            idx = 0
        if idx >= 0:
            self.cmb_map.setCurrentIndex(idx)
        self.cmb_map.blockSignals(False)
        self.append_log(f'[panel] Harita listesi yenilendi ({len(maps)} adet)')

    def add_map_to_combo(self, path):
        i = self.cmb_map.findData(path)
        if i < 0:
            self.cmb_map.addItem(os.path.basename(path), path)
            i = self.cmb_map.count() - 1
        self.cmb_map.setCurrentIndex(i)

    def choose_map_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'Harita YAML seç', MAPS, 'Harita (*.yaml)')
        if path:
            self.add_map_to_combo(path)
            _mi = self.cmb_mode.findData('amcl')
            if _mi >= 0:
                self.cmb_mode.setCurrentIndex(_mi)
            self.append_log(f'[panel] Harita seçildi: {path}')

    # ------------------------------------------------------------ UI
    def build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(14, 12, 14, 8)

        head = QHBoxLayout()
        title = QLabel('CTBOT')
        title.setFont(QFont('Sans', 18, QFont.Bold))
        head.addWidget(title)
        head.addWidget(QLabel('kontrol paneli'))
        head.addStretch(1)
        self.lbl_ros = QLabel('ROS: -')
        self.lbl_map = QLabel('harita: -')
        self.lbl_scan = QLabel('tarama: -')
        self.lbl_clock = QLabel('saat: -')
        for w in (self.lbl_ros, self.lbl_map, self.lbl_scan, self.lbl_clock):
            w.setStyleSheet(
                f'color:{THEME["muted"]}; background:#12151A;'
                f'border:1px solid {THEME["border"]}; border-radius:9px;'
                f'padding:3px 10px;')
            w.setFont(QFont('Monospace', 10))
            head.addWidget(w)
            head.addSpacing(10)
        v.addLayout(head)

        self.tabs = QTabWidget()
        v.addWidget(self.tabs, 1)
        self.build_main_tab()
        self.build_nav_tab()
        self.build_graph_tab()
        self.build_teleop_tab()
        self.build_param_tab()
        self.build_log_tab()
        self.tabs.currentChanged.connect(self.on_tab_changed)

        sb = self.statusBar()
        self.lbl_batt = QLabel('pil: -')
        self.lbl_batt.setToolTip(
            '3S LiPo şarj durumu (GPIO36 pil bölücü → /battery).\n'
            '12 V şalter kapalıyken ölçüm gelmez.')
        self.lbl_pose = QLabel('poz: -')
        self.lbl_goal = QLabel('hedef: -')
        self.lbl_explore = QLabel('keşif: durduruldu')
        self.lbl_launch_sb = QLabel('launch: -')
        for w in (self.lbl_batt, self.lbl_pose, self.lbl_goal,
                  self.lbl_explore, self.lbl_launch_sb):
            sb.addWidget(w)

    def build_main_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        self.lbl_stack = QLabel('Durduruldu')
        self.lbl_stack.setWordWrap(True)
        self.lbl_stack.setStyleSheet('font-size:15px; font-weight:bold;')
        v.addWidget(self.lbl_stack)

        row = QHBoxLayout()
        row.addWidget(QLabel('Mod'))
        self.cmb_mode = QComboBox()
        self.cmb_mode.addItem('Keşif (SLAM)', 'explore')
        self.cmb_mode.addItem('Teleop SLAM (manuel)', 'manual')
        self.cmb_mode.addItem('Harita (AMCL)', 'amcl')
        self.cmb_mode.setToolTip(
            'Keşif: SLAM + Nav2 + otonom explorer.\n'
            'Teleop SLAM: sadece SLAM başlar; Teleop/gamepad ile sürüp '
            'manuel harita çıkarırsın (explorer yok).\n'
            'Harita: seçili statik harita + AMCL; keşif yok.')
        row.addWidget(self.cmb_mode, 1)
        v.addLayout(row)

        mrow = QHBoxLayout()
        mrow.addWidget(QLabel('Harita'))
        self.cmb_map = QComboBox()
        maps = self.maps()
        for mp in maps:
            self.cmb_map.addItem(os.path.basename(mp), mp)
        mrow.addWidget(self.cmb_map, 1)
        b_ref = QPushButton('Yenile')
        b_ref.clicked.connect(self.refresh_maps)
        b_ref.setToolTip('maps/ klasörünü yeniden tara.')
        b_file = QPushButton('Dosya...')
        b_file.clicked.connect(self.choose_map_file)
        b_file.setToolTip('Başka bir klasördeki harita YAML dosyasını seç.')
        mrow.addWidget(b_ref)
        mrow.addWidget(b_file)
        self.cmb_map.setToolTip(
            'AMCL için kullanılacak harita. Kendi kaydettiğin haritayı '
            'Yenile/Dosya ile ekle.')
        v.addLayout(mrow)

        row2 = QHBoxLayout()
        self.btn_start = QPushButton('▶  Başlat')
        self.btn_start.setProperty('cls', 'primary')
        self.btn_start.setMinimumHeight(52)
        self.btn_start.setFont(QFont('Sans', 16, QFont.Bold))
        self.btn_start.clicked.connect(self.start_stack)
        self.btn_stop = QPushButton('■  Durdur')
        self.btn_stop.setProperty('cls', 'danger')
        self.btn_stop.setMinimumHeight(52)
        self.btn_stop.setFont(QFont('Sans', 16, QFont.Bold))
        for _b, _c in ((self.btn_start, THEME['success']),
                       (self.btn_stop, THEME['danger'])):
            _cq = QColor(_c)
            _cq.setAlpha(110)          # glow bir tık kısık
            _glow = QGraphicsDropShadowEffect(_b)
            _glow.setBlurRadius(12)
            _glow.setColor(_cq)
            _glow.setOffset(0, 0)
            _b.setGraphicsEffect(_glow)
        self.btn_stop.clicked.connect(lambda: self.stop_stack(clean=True))
        self.btn_start.setToolTip(
            'Seçili modun launch’ını başlatır; Keşif’te SLAM + keşif otomatik.')
        self.btn_stop.setToolTip(
            'Launch + keşif + simülasyonu kapatır (kill_sim).')
        row2.addWidget(self.btn_start, 2)
        row2.addWidget(self.btn_stop, 1)
        v.addLayout(row2)

        # Gerçek robot: Nav2 + mission BT'yi GUI'den yeniden başlatma.
        # (Keşif/Harita launch'ı sim modunda bu düğmeden bağımsız çalışır.)
        self.grp_nav2 = QGroupBox('Nav2 (gerçek robot)')
        rn = QHBoxLayout(self.grp_nav2)
        self.lbl_nav2 = QLabel('durum: -')
        self.lbl_nav2.setStyleSheet('color:#9aa0aa;')
        self.btn_nav2_restart = QPushButton('Nav2’yi yeniden başlat')
        self.btn_nav2_restart.setToolTip(
            'Nav2 + mission BT süreçlerini durdurup yeniden başlatır\n'
            '(use_sim_time=false; SLAM/LiDAR/agent çalışmaya devam eder).\n'
            'Aktif hedef iptal olur.')
        self.btn_nav2_restart.clicked.connect(self.restart_nav2)
        rn.addWidget(self.lbl_nav2, 1)
        rn.addWidget(self.btn_nav2_restart)
        v.addWidget(self.grp_nav2)
        if self.sim:
            self.grp_nav2.setVisible(False)

        row_gz = QHBoxLayout()
        self.btn_gz = QPushButton('Gazebo GUI aç')
        self.btn_gz.setToolTip(
            'Çalışan Gazebo server’ına GUI bağlar (yeni server açmaz).')
        self.btn_gz.clicked.connect(self.start_gazebo_gui)
        self.btn_gz_stop = QPushButton('Gazebo GUI kapat')
        self.btn_gz_stop.clicked.connect(self.stop_gazebo_gui)
        row_gz.addWidget(self.btn_gz)
        row_gz.addWidget(self.btn_gz_stop)
        row_gz.addStretch(1)
        v.addLayout(row_gz)

        g_lb = QGroupBox('Lichtblick (web)')
        rl = QHBoxLayout(g_lb)
        self.lbl_lb = QLabel('Durum: kapalı')
        self.lbl_lb.setStyleSheet('color:#9aa0aa;')
        self.btn_lb_start = QPushButton('Başlat')
        self.btn_lb_start.setToolTip(
            'Lichtblick container + foxglove_bridge başlat (8081 / 8765).')
        self.btn_lb_start.clicked.connect(self.lb_start)
        self.btn_lb_stop = QPushButton('Durdur')
        self.btn_lb_stop.setToolTip(
            'foxglove_bridge ve Lichtblick container kapat.')
        self.btn_lb_stop.clicked.connect(self.lb_stop)
        self.btn_lb_open = QPushButton('Tarayıcıda aç')
        self.btn_lb_open.setToolTip('Helium ile http://127.0.0.1:8081 aç.')
        self.btn_lb_open.clicked.connect(self.lb_open_browser)
        rl.addWidget(self.lbl_lb, 1)
        rl.addWidget(self.btn_lb_start)
        rl.addWidget(self.btn_lb_stop)
        rl.addWidget(self.btn_lb_open)
        v.addWidget(g_lb)

        g_btick = QGroupBox('BTick (BT izleme)')
        vb = QVBoxLayout(g_btick)
        rb = QHBoxLayout()
        self.lbl_btick = QLabel('Durum: kapalı')
        self.lbl_btick.setStyleSheet('color:#9aa0aa;')
        self.btn_btick_start = QPushButton('Başlat')
        self.btn_btick_start.setToolTip(
            'BTick container başlat (web 3000, Groot2 1667/1669).')
        self.btn_btick_start.clicked.connect(self.btick_start)
        self.btn_btick_stop = QPushButton('Durdur')
        self.btn_btick_stop.setToolTip('BTick container durdur.')
        self.btn_btick_stop.clicked.connect(self.btick_stop)
        self.btn_btick_open = QPushButton('Tarayıcıda aç')
        self.btn_btick_open.setToolTip(
            'Helium ile http://127.0.0.1:3000 aç; '
            'BTick’te Groot2 → mission 1667 / Nav2 1669.')
        self.btn_btick_open.clicked.connect(self.btick_open_browser)
        rb.addWidget(self.lbl_btick, 1)
        rb.addWidget(self.btn_btick_start)
        rb.addWidget(self.btn_btick_stop)
        rb.addWidget(self.btn_btick_open)
        vb.addLayout(rb)
        self.lbl_btick_ports = QLabel(
            'Groot2: mission 1667 · Nav2 1669 · web 3000')
        self.lbl_btick_ports.setStyleSheet('color:#9aa0aa; font-size:11px;')
        vb.addWidget(self.lbl_btick_ports)
        v.addWidget(g_btick)

        g_speed = QGroupBox('Otonom sürüş')
        rs = QHBoxLayout(g_speed)
        rs.addWidget(QLabel('hız [m/s]'))
        self.sp_auto_speed = QDoubleSpinBox()
        self.sp_auto_speed.setRange(0.10, 0.60)
        self.sp_auto_speed.setSingleStep(0.05)
        self.sp_auto_speed.setDecimals(2)
        self.sp_auto_speed.setValue(0.30)
        self.sp_auto_speed.setToolTip(
            'Nav2 RPP desired_linear_vel: keşif ve waypoint hızı.\n'
            'Canlıdır; kalıcı için Parametreler → Dosyalar → nav2_params.yaml.')
        rs.addWidget(self.sp_auto_speed)
        b_apply = QPushButton('Uygula')
        b_apply.clicked.connect(self.apply_auto_speed)
        b_apply.setToolTip('Nav2 controller_server FollowPath.desired_linear_vel')
        rs.addWidget(b_apply)
        rs.addStretch(1)
        v.addWidget(g_speed)

        self.grp_explore = QGroupBox('Keşif ayarları')
        f = QGridLayout(self.grp_explore)
        self.sp_min_size = QDoubleSpinBox(); self.sp_min_size.setDecimals(3)
        self.sp_min_size.setRange(0.0, 0.5); self.sp_min_size.setSingleStep(0.01)
        self.sp_min_size.setValue(0.0)
        self.sp_unknown = QDoubleSpinBox(); self.sp_unknown.setDecimals(2)
        self.sp_unknown.setRange(0.0, 5.0); self.sp_unknown.setSingleStep(0.1)
        self.sp_unknown.setValue(0.5)
        self.sp_useful = QDoubleSpinBox(); self.sp_useful.setDecimals(2)
        self.sp_useful.setRange(0.0, 1.0); self.sp_useful.setSingleStep(0.01)
        self.sp_useful.setValue(0.04)
        self.sp_gain_m = QDoubleSpinBox(); self.sp_gain_m.setDecimals(3)
        self.sp_gain_m.setRange(0.0, 0.2); self.sp_gain_m.setSingleStep(0.005)
        self.sp_gain_m.setValue(0.02)
        self.sp_big_unknown = QDoubleSpinBox(); self.sp_big_unknown.setDecimals(1)
        self.sp_big_unknown.setRange(0.5, 20.0); self.sp_big_unknown.setSingleStep(0.5)
        self.sp_big_unknown.setValue(2.0)
        self.sp_standoff = QDoubleSpinBox(); self.sp_standoff.setDecimals(2)
        self.sp_standoff.setRange(0.2, 1.0); self.sp_standoff.setSingleStep(0.05)
        self.sp_standoff.setValue(0.55)
        self.sp_min_goal = QDoubleSpinBox(); self.sp_min_goal.setDecimals(2)
        self.sp_min_goal.setRange(0.1, 2.0); self.sp_min_goal.setSingleStep(0.05)
        self.sp_min_goal.setValue(0.25)
        self.sp_hard = QSpinBox(); self.sp_hard.setRange(20, 600)
        self.sp_hard.setSingleStep(10); self.sp_hard.setValue(120)
        self.sp_gain = QDoubleSpinBox(); self.sp_gain.setDecimals(1)
        self.sp_gain.setRange(0.0, 10.0); self.sp_gain.setValue(3.0)
        self.chk_return = QCheckBox('Bitince eve dön')
        self.chk_return.setChecked(True)
        rows = [
            ('min_frontier_size [m²]', self.sp_min_size, 0, 0),
            ('min_unknown_area [m²]', self.sp_unknown, 0, 2),
            ('min_useful_gain [m²]', self.sp_useful, 1, 0),
            ('min_gain_per_m [m²/m]', self.sp_gain_m, 1, 2),
            ('big_unknown_area [m²]', self.sp_big_unknown, 2, 0),
            ('standoff [m]', self.sp_standoff, 2, 2),
            ('min_goal_distance [m]', self.sp_min_goal, 3, 0),
            ('hard_give_up [s]', self.sp_hard, 3, 2),
            ('gain_weight', self.sp_gain, 4, 0),
        ]
        for text, sp, r, c in rows:
            f.addWidget(QLabel(text), r, c)
            f.addWidget(sp, r, c + 1)
        f.addWidget(self.chk_return, 4, 2)
        tips = {
            self.sp_min_size: (
                'Bir frontier kümesinin kabul edilmesi için gereken en küçük alan (m²).\n'
                '0 = bu boyut filtresi kapalı; küçük kümeler min_useful_gain ile elenir.'),
            self.sp_unknown: (
                'Frontier’ın arkasındaki bilinmeyen bölgenin en küçük alanı (m²).\n'
                'Bunun altındaki delikler lidar kırıntısı sayılır ve hedef olmaz.'),
            self.sp_useful: (
                'Oda/kapı olmayan bir frontier için en küçük kazanç (m²).\n'
                'Altındaki hedefler kovalanmaz; duvar dibindeki kırıntıları engeller.'),
            self.sp_gain_m: (
                'Kazanç / yol oranı eşiği (m²/m). Uzaktaki küçük kazançları eler.\n'
                'Örn. 0,02 → 6 m uzaktaki hedef en az ~0,12 m² olmalı.'),
            self.sp_big_unknown: (
                'Arkasındaki bilinmeyen alan bu değerden büyükse “oda/kapı” sayılır (m²).\n'
                'Küçük frontier kazancı ve yüksek cost’a rağmen hedef kabul edilir.'),
            self.sp_standoff: (
                'Hedef, frontier’dan bu kadar geriye çekilir (m).\n'
                'Duvara fazla yaklaşmayı önler; büyük değer kapıyı görmeyi kolaylaştırır.'),
            self.sp_min_goal: (
                'Bir frontier’ın hedef olması için robottan en az bu kadar uzak olması (m).\n'
                'Çok yakın hedefleri eler.'),
            self.sp_hard: (
                'Aday frontier kalmadığında bu süre (s) sonunda keşif biter/eve döner.\n'
                'Kapsama kapısına takılıp sonsuz beklemeyi önler.'),
            self.sp_gain: (
                'Skorda kazancın ağırlığı: 1 m² kazanç bu kadar metre yola bedel sayılır.\n'
                'Büyük değer büyük alanları tercih eder.'),
        }
        for widget, text in tips.items():
            widget.setToolTip(text)
        self.chk_return.setToolTip(
            'Keşif bitince (veya hard give-up) başlangıç noktasına döner.')
        self.grp_explore.setToolTip(
            'Keşif hedef seçimini ve durma davranışını belirleyen parametreler.\n'
            'Alanların üzerine gelince ayrıntılı açıklama görünür.')
        label_tips = {
            'min_frontier_size [m²]': tips[self.sp_min_size],
            'min_unknown_area [m²]': tips[self.sp_unknown],
            'min_useful_gain [m²]': tips[self.sp_useful],
            'min_gain_per_m [m²/m]': tips[self.sp_gain_m],
            'big_unknown_area [m²]': tips[self.sp_big_unknown],
            'standoff [m]': tips[self.sp_standoff],
            'min_goal_distance [m]': tips[self.sp_min_goal],
            'hard_give_up [s]': tips[self.sp_hard],
            'gain_weight': tips[self.sp_gain],
        }
        for i in range(f.count()):
            item_w = f.itemAt(i).widget()
            if isinstance(item_w, QLabel) and item_w.text() in label_tips:
                item_w.setToolTip(label_tips[item_w.text()])
        info = QLabel('İpucu: alan veya etiket üzerine gelince açıklama; '
                      'tümü için Açıklamalar.')
        info.setStyleSheet('color:#777; font-size:11px;')
        b_help = QPushButton('Açıklamalar')
        b_help.clicked.connect(self.show_explore_help)
        f.addWidget(info, 5, 0, 1, 3)
        f.addWidget(b_help, 5, 3)
        v.addWidget(self.grp_explore)

        note = QLabel(
            'Sim modu: Başlat seçili launch’ı açar. Gerçek mod (--real): '
            'Başlat PC’de SLAM/AMCL + Nav2’yi (Keşif’te ayrıca explorer’ı) '
            'başlatır; Pi’de agent + LiDAR + TF açık olmalıdır.')
        note.setWordWrap(True)
        note.setStyleSheet('color:#9aa0aa;')
        v.addWidget(note)
        v.addStretch(1)

        if maps:
            _mi = self.cmb_mode.findData('amcl')
            if _mi >= 0:
                self.cmb_mode.setCurrentIndex(_mi)
        self.cmb_mode.currentIndexChanged.connect(self.on_mode_changed)
        self.on_mode_changed()
        self.tabs.addTab(w, 'Ana')

    def build_nav_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        g = QGroupBox('Waypoint')
        f = QGridLayout(g)
        self.sp_wx = QDoubleSpinBox(); self.sp_wx.setRange(-50, 50)
        self.sp_wx.setDecimals(2); self.sp_wx.setSingleStep(0.1)
        self.sp_wy = QDoubleSpinBox(); self.sp_wy.setRange(-50, 50)
        self.sp_wy.setDecimals(2); self.sp_wy.setSingleStep(0.1)
        self.sp_wyaw = QDoubleSpinBox(); self.sp_wyaw.setRange(-180, 180)
        self.sp_wyaw.setDecimals(0); self.sp_wyaw.setSingleStep(15)
        self.sp_wx.setToolTip('Hedefin map çerçevesindeki x koordinatı (m).')
        self.sp_wy.setToolTip('Hedefin map çerçevesindeki y koordinatı (m).')
        self.sp_wyaw.setToolTip('Hedefte istenen yön (derece); 0 = +x.')
        f.addWidget(QLabel('x [m]'), 0, 0); f.addWidget(self.sp_wx, 0, 1)
        f.addWidget(QLabel('y [m]'), 1, 0); f.addWidget(self.sp_wy, 1, 1)
        f.addWidget(QLabel('yaw [°]'), 2, 0); f.addWidget(self.sp_wyaw, 2, 1)
        b = QPushButton('Hedefe git')
        b.clicked.connect(self.send_numeric_goal)
        f.addWidget(b, 3, 0, 1, 2)
        v.addWidget(g)

        row = QHBoxLayout()
        b1 = QPushButton('Hedef iptal'); b1.clicked.connect(self.node.cancel_all)
        b2 = QPushButton('Eve dön'); b2.clicked.connect(self.go_home)
        b3 = QPushButton('0,5 m geri'); b3.clicked.connect(self.node.backup)
        b1.setToolTip('Aktif Nav2 hedeflerini iptal eder (recovery dahil).')
        b2.setToolTip('(0,0) noktasına döner.')
        b3.setToolTip('Nav2 backup ile 0,5 m geri manevra yapar.')
        row.addWidget(b1); row.addWidget(b2); row.addWidget(b3)
        v.addLayout(row)

        g2 = QGroupBox('Konum düzeltme (initialpose)')
        f2 = QGridLayout(g2)
        self.sp_ix = QDoubleSpinBox(); self.sp_ix.setRange(-50, 50)
        self.sp_ix.setDecimals(2); self.sp_ix.setSingleStep(0.1)
        self.sp_iy = QDoubleSpinBox(); self.sp_iy.setRange(-50, 50)
        self.sp_iy.setDecimals(2); self.sp_iy.setSingleStep(0.1)
        self.sp_iyaw = QDoubleSpinBox(); self.sp_iyaw.setRange(-180, 180)
        self.sp_iyaw.setDecimals(0); self.sp_iyaw.setSingleStep(15)
        self.sp_ix.setToolTip('AMCL’e verilecek başlangıç x koordinatı (m).')
        self.sp_iy.setToolTip('AMCL’e verilecek başlangıç y koordinatı (m).')
        self.sp_iyaw.setToolTip('AMCL’e verilecek başlangıç yönü (derece).')
        f2.addWidget(QLabel('x [m]'), 0, 0); f2.addWidget(self.sp_ix, 0, 1)
        f2.addWidget(QLabel('y [m]'), 1, 0); f2.addWidget(self.sp_iy, 1, 1)
        f2.addWidget(QLabel('yaw [°]'), 2, 0); f2.addWidget(self.sp_iyaw, 2, 1)
        b_init = QPushButton('Bu noktaya konumlan')
        b_init.clicked.connect(self.send_initial_pose)
        f2.addWidget(b_init, 3, 0, 1, 2)
        lrow = QHBoxLayout()
        b_ls = QPushButton('Global lokalizer başlat')
        b_ls.clicked.connect(self.start_localizer)
        b_lx = QPushButton('Durdur')
        b_lx.clicked.connect(self.stop_localizer)
        b_la = QPushButton('Şimdi ara')
        b_la.clicked.connect(self.node.global_search)
        lrow.addWidget(b_ls); lrow.addWidget(b_lx); lrow.addWidget(b_la)
        f2.addLayout(lrow, 4, 0, 1, 2)
        self.lbl_amcl = QLabel('AMCL: -')
        f2.addWidget(self.lbl_amcl, 5, 0, 1, 2)
        v.addWidget(g2)

        g3 = QGroupBox('Harita')
        r3 = QHBoxLayout(g3)
        b4 = QPushButton('Kaydet'); b4.clicked.connect(self.save_map)
        b5 = QPushButton('Yükle'); b5.clicked.connect(self.load_map)
        r3.addWidget(b4); r3.addWidget(b5)
        v.addWidget(g3)
        v.addStretch(1)
        self.tabs.addTab(w, 'Navigasyon')

    def build_graph_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        info = QLabel(
            'Waypoint senaryosu — noktalar YAML dosyasından okunur. '
            'Çalıştır, mission BT’yi (StartRoute) tetikler: her noktaya '
            'Nav2 NavigateToPose ile gider; dwell ve aksiyonlar YAML’dan gelir.')
        info.setWordWrap(True)
        v.addWidget(info)

        rowp = QHBoxLayout()
        rowp.addWidget(QLabel('Waypoint dosyası'))
        self.ed_graph = QLineEdit(
            os.path.join(ROOT, 'src', 'ctbot_mission_bt', 'config',
                         'waypoints.yaml'))
        rowp.addWidget(self.ed_graph, 1)
        b_browse = QPushButton('Gözat')
        b_browse.clicked.connect(self.choose_graph_file)
        rowp.addWidget(b_browse)
        v.addLayout(rowp)

        row = QHBoxLayout()
        row.addWidget(QLabel('İlk indeks'))
        self.sp_start_id = QSpinBox()
        self.sp_start_id.setRange(0, 999)
        self.sp_start_id.setValue(0)
        row.addWidget(self.sp_start_id)
        row.addSpacing(12)
        row.addWidget(QLabel('Son indeks'))
        self.sp_goal_id = QSpinBox()
        self.sp_goal_id.setRange(0, 999)
        self.sp_goal_id.setValue(5)
        row.addWidget(self.sp_goal_id)
        row.addSpacing(12)
        row.addWidget(QLabel('Döngü'))
        self.sp_graph_loop = QSpinBox()
        self.sp_graph_loop.setRange(0, 999)
        self.sp_graph_loop.setValue(1)
        self.sp_graph_loop.setToolTip('0 = sonsuz; 1 = bir gidiş-dönüş')
        row.addWidget(self.sp_graph_loop)
        row.addStretch(1)
        v.addLayout(row)

        row2 = QHBoxLayout()
        b_run = QPushButton('Rotayı çalıştır')
        b_run.setProperty('cls', 'primary')
        b_run.clicked.connect(self.start_graph_route)
        b_stop = QPushButton('Durdur')
        b_stop.setProperty('cls', 'danger')
        b_stop.clicked.connect(self.stop_graph_route)
        row2.addWidget(b_run)
        row2.addWidget(b_stop)
        row2.addStretch(1)
        v.addLayout(row2)

        self.lbl_graph = QLabel('Waypoint: hazır')
        self.lbl_graph.setWordWrap(True)
        v.addWidget(self.lbl_graph)

        note = QLabel(
            'Çalıştır, mission BT’ye (StartRoute) hedef gönderir: '
            'LoadWaypoints → her noktaya NavigateToPose → Dwell → aksiyonlar. '
            'Döngü=1 bir tur; 0 = sonsuz. İlk/Son indeks, YAML içindeki '
            'noktaların aralığını seçer (Son < İlk ise tüm liste). '
            'Dinamik engel ve recovery Nav2 tarafındadır. Durdur, aktif '
            'görevi iptal eder.')
        note.setWordWrap(True)
        note.setStyleSheet('color:#9aa0aa;')
        v.addWidget(note)
        v.addStretch(1)
        self.graph_tab = w
        self.tabs.addTab(w, 'Waypoint')

    def start_graph_route(self):
        if getattr(self.node, 'mission_active', False):
            self.append_log('[mission] zaten çalışıyor')
            return
        start = int(self.sp_start_id.value())
        goal = int(self.sp_goal_id.value())
        loop = int(self.sp_graph_loop.value())
        ok = self.node.start_mission(
            start, goal, loop, pause=0.0, navigate=True,
            waypoints_file=self.ed_graph.text().strip())
        if ok:
            self.lbl_graph.setText(
                f'Mission BT: nokta {start}→{goal} çalışıyor (döngü={loop})...')
        else:
            self.lbl_graph.setText(
                'Mission BT başlatılamadı — Nav2/CTBOT mission aktif mi?')

    def stop_graph_route(self):
        self.node.stop_mission()
        self.lbl_graph.setText('Mission BT: durduruluyor...')

    def on_mission_feedback(self, fb):
        state = getattr(fb, 'state', '')
        cur = getattr(fb, 'current_node', 0)
        nxt = getattr(fb, 'next_node', 0)
        loop_i = getattr(fb, 'loop_index', 0)
        self.lbl_graph.setText(
            f'Mission BT: {state} — nokta {cur} → {nxt} '
            f'(tur {loop_i})')

    def on_mission_done(self, ok, message):
        if ok:
            self.lbl_graph.setText(f'Mission BT: tamamlandı — {message}')
        elif message and 'iptal' in message.lower():
            self.lbl_graph.setText(f'Mission BT: durduruldu — {message}')
        else:
            self.lbl_graph.setText(f'Mission BT: başarısız — {message}')

    def on_graph_reloaded(self, ok):
        n, e = getattr(self, '_graph_counts', (0, 0))
        if ok and e > 0 and n >= 2:
            self.lbl_graph.setText(
                f'Grafik: yüklendi (hazır) — {n} düğüm, {e} kenar')
        elif ok:
            self.lbl_graph.setText(
                f'Grafik: yüklendi ama {n} düğüm/{e} kenar — rota çıkmaz')
        else:
            self.lbl_graph.setText(
                'Grafik: yüklenemedi — Log sekmesine bak')

    def choose_graph_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'Waypoint dosyası seç',
            os.path.join(ROOT, 'src', 'ctbot_mission_bt', 'config'),
            'YAML (*.yaml *.yml)')
        if path:
            self.ed_graph.setText(path)

    def reload_graph(self):
        path = self.ed_graph.text().strip()
        if not path or not os.path.isfile(path):
            self.lbl_graph.setText('Grafik: dosya bulunamadı')
            return
        # Route Tool sık sık kök routes/active.geojson'a kaydediyor. Kaynak
        # dosya buysa ve kök kopya daha yeniyse otomatik içe al.
        try:
            root_copy = os.path.join(ROOT, 'routes', 'active.geojson')
            src_copy = os.path.join(PKG, 'routes', 'active.geojson')
            if (os.path.abspath(path) == os.path.abspath(src_copy)
                    and os.path.isfile(root_copy)
                    and os.path.getmtime(root_copy) > os.path.getmtime(path)):
                shutil.copyfile(root_copy, path)
                self.append_log(
                    '[route] kök routes/active.geojson daha yeniydi; '
                    'src/ctbot/routes/active.geojson içine alındı')
        except Exception as e:
            self.append_log(f'[route] kök grafik içe alma hatası: {e}')
        nodes = edges = 0
        try:
            with open(path, encoding='utf-8') as f:
                d = json.load(f)
            for ft in d.get('features', []):
                if ft.get('geometry', {}).get('type') == 'Point':
                    nodes += 1
                else:
                    edges += 1
        except Exception as e:
            self.lbl_graph.setText(f'Grafik: JSON hatası — {e}')
            return
        self._graph_counts = (nodes, edges)
        if edges == 0 or nodes < 2:
            self.lbl_graph.setText(
                f'Grafik: {nodes} düğüm, {edges} kenar — rota için en az '
                '2 düğüm + kenar gerekli; Route Tool’da Edge ekle')
        else:
            self.lbl_graph.setText(
                f'Grafik: {nodes} düğüm, {edges} kenar yükleniyor...')
        self.node.reload_route_graph(path)
        self.append_log(f'[route] grafik reload: {path} ({nodes} düğüm, {edges} kenar)')

    def clear_graph(self):
        # aktif grafiği placeholder ile değiştir: hem sunucu hem dosya temiz
        src = os.path.join(PKG, 'routes', 'placeholder.geojson')
        dst = os.path.join(PKG, 'routes', 'active.geojson')
        try:
            shutil.copyfile(src, dst)
        except Exception as e:
            self.append_log(f'[route] temizleme hatası: {e}')
            return
        self.ed_graph.setText(dst)
        self.node.reload_route_graph(dst)
        self.lbl_graph.setText(
            'Eski grafik kaldırıldı. Route Tool ile yeni grafik çiz, '
            'Save et (active.geojson), sonra Grafiği yeniden yükle.')
        self.append_log('[route] eski grafik kaldırıldı (active=placeholder)')

    def build_route_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        info = QLabel(
            'Bu sekme eski serbest yay editörüdür. Waypoint senaryosu için '
            '“Waypoint” sekmesini kullan (YAML + mission BT).')
        info.setWordWrap(True)
        v.addWidget(info)

        self.route_table = QTableWidget(0, 4)
        self.route_table.setHorizontalHeaderLabels(
            ['#', 'Nokta', 'Hız [m/s]', 'Duraklama [s]'])
        self.route_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.route_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.route_table.horizontalHeader().setStretchLastSection(True)
        self.route_table.setColumnWidth(0, 40)
        self.route_table.setColumnWidth(1, 70)
        self.route_table.setColumnWidth(2, 100)
        self.route_table.itemChanged.connect(self.on_route_item_changed)
        self.route_table.itemSelectionChanged.connect(self.on_route_selected)
        v.addWidget(self.route_table, 1)

        row = QHBoxLayout()
        b_new = QPushButton('Yeni segment')
        b_new.clicked.connect(self.add_route_segment)
        b_del = QPushButton('Segment sil')
        b_del.clicked.connect(self.remove_route_segment)
        b_undo = QPushButton('Son noktayı geri al')
        b_undo.clicked.connect(self.undo_route_point)
        b_clear = QPushButton('Temizle')
        b_clear.clicked.connect(self.clear_route)
        row.addWidget(b_new)
        row.addWidget(b_del)
        row.addWidget(b_undo)
        row.addWidget(b_clear)
        v.addLayout(row)

        row2 = QHBoxLayout()
        row2.addWidget(QLabel('Döngü'))
        self.sp_loop = QSpinBox()
        self.sp_loop.setRange(0, 999)
        self.sp_loop.setValue(1)
        self.sp_loop.setToolTip('0 = sonsuz döngü')
        row2.addWidget(self.sp_loop)
        b_prev = QPushButton('Önizle')
        b_prev.clicked.connect(lambda: self.preview_route())
        b_save = QPushButton('Kaydet')
        b_save.clicked.connect(self.save_route)
        b_load = QPushButton('Yükle')
        b_load.clicked.connect(self.load_route)
        b_run = QPushButton('▶  Çalıştır')
        b_run.setProperty('cls', 'primary')
        b_run.clicked.connect(self.start_route)
        b_stop = QPushButton('■  Durdur')
        b_stop.setProperty('cls', 'danger')
        b_stop.clicked.connect(self.stop_route)
        self.chk_avoid = QCheckBox('Engelden kaçın (Nav2)')
        self.chk_avoid.setChecked(True)
        self.chk_avoid.setToolTip(
            'Açıkken kontrol noktaları arası yol Nav2 planlayıcısıyla '
            'duvarlardan kaçınarak üretilir. Kapalıyken serbest '
            'Catmull-Rom eğrisi kullanılır.')
        self.chk_avoid.toggled.connect(
            lambda _: self.preview_route())
        row2.addWidget(self.chk_avoid)
        row2.addWidget(b_prev)
        row2.addWidget(b_save)
        row2.addWidget(b_load)
        row2.addWidget(b_run)
        row2.addWidget(b_stop)
        v.addLayout(row2)

        row3 = QHBoxLayout()
        row3.addWidget(QLabel('Nokta'))
        self.cmb_pt = QComboBox()
        self.cmb_pt.setMinimumWidth(56)
        self.cmb_pt.currentIndexChanged.connect(self.load_point_editor)
        row3.addWidget(self.cmb_pt)
        row3.addWidget(QLabel('X'))
        self.sp_px = QDoubleSpinBox()
        self.sp_px.setRange(-100.0, 100.0)
        self.sp_px.setDecimals(2)
        self.sp_px.setSingleStep(0.05)
        row3.addWidget(self.sp_px)
        row3.addWidget(QLabel('Y'))
        self.sp_py = QDoubleSpinBox()
        self.sp_py.setRange(-100.0, 100.0)
        self.sp_py.setDecimals(2)
        self.sp_py.setSingleStep(0.05)
        row3.addWidget(self.sp_py)
        b_apply_pt = QPushButton('Noktayı uygula')
        b_apply_pt.clicked.connect(self.apply_point_editor)
        row3.addWidget(b_apply_pt)
        row3.addStretch(1)
        v.addLayout(row3)

        self.lbl_route = QLabel('Rota: boş')
        self.lbl_route.setWordWrap(True)
        v.addWidget(self.lbl_route)
        note = QLabel(
            'Mor küre = kontrol noktası (üzerindeki sayı sırası); turkuaz '
            'küçük küre = yay tutamacı (çekince araya via noktası ekler); '
            'turuncu halka + saydam disk = sürükleme alanı; mavi kare = '
            'robot; pembe çizgi = rota. “Interact” aracıyla küreleri veya '
            'yay tutamaçlarını sürükleyebilir, X/Y alanlarından da '
            'taşıyabilirsin. “Engelden kaçın” açıkken planlayıcı + smoother '
            'kullanılır.')
        note.setWordWrap(True)
        note.setStyleSheet('color:#9aa0aa;')
        v.addWidget(note)
        v.addStretch(1)
        self.route_tab = w
        self.tabs.addTab(w, 'Rota')

    def build_teleop_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        g = QGridLayout()
        self.btn_f = QPushButton('▲'); self.btn_b = QPushButton('▼')
        self.btn_l = QPushButton('◀'); self.btn_r = QPushButton('▶')
        self.btn_stop = QPushButton('■  DUR')
        for b, key in ((self.btn_f, 'f'), (self.btn_b, 'b'),
                       (self.btn_l, 'l'), (self.btn_r, 'r')):
            b.pressed.connect(lambda k=key: self.teleop_set(k, True))
            b.released.connect(lambda k=key: self.teleop_set(k, False))
        self.btn_stop.clicked.connect(self.teleop_stop)
        for b in (self.btn_f, self.btn_b, self.btn_l, self.btn_r, self.btn_stop):
            b.setMinimumHeight(42)
        g.addWidget(self.btn_f, 0, 1)
        g.addWidget(self.btn_l, 1, 0)
        g.addWidget(self.btn_stop, 1, 1)
        g.addWidget(self.btn_r, 1, 2)
        g.addWidget(self.btn_b, 2, 1)
        v.addLayout(g)

        row = QHBoxLayout()
        row.addWidget(QLabel('hız [m/s]'))
        self.sp_lin = QDoubleSpinBox(); self.sp_lin.setRange(0.05, 0.5)
        self.sp_lin.setSingleStep(0.05); self.sp_lin.setValue(0.20)
        self.sp_lin.setToolTip('Teleop ileri/geri hızı (m/s).')
        row.addWidget(self.sp_lin)
        row.addWidget(QLabel('dönüş [rad/s]'))
        self.sp_ang = QDoubleSpinBox(); self.sp_ang.setRange(0.2, 1.5)
        self.sp_ang.setSingleStep(0.1); self.sp_ang.setValue(0.7)
        self.sp_ang.setToolTip('Teleop dönüş hızı (rad/s).')
        row.addWidget(self.sp_ang)
        v.addLayout(row)

        g2 = QGroupBox('Nav2 kontrolcüsü')
        r2 = QHBoxLayout(g2)
        b1 = QPushButton('Kontrolcüyü durdur')
        b1.clicked.connect(lambda: self.node.set_controller(False))
        b2 = QPushButton('Başlat')
        b2.clicked.connect(lambda: self.node.set_controller(True))
        r2.addWidget(b1); r2.addWidget(b2)
        v.addWidget(g2)

        g3 = QGroupBox('Gamepad')
        r3 = QHBoxLayout(g3)
        self.btn_gp = QPushButton('Başlat')
        self.btn_gp.clicked.connect(self.gamepad_toggle)
        self.btn_gp_ref = QPushButton('Yenile')
        self.btn_gp_ref.clicked.connect(self.gamepad_refresh)
        self.lbl_gp = QLabel('Gamepad: bulunamadı')
        r3.addWidget(self.btn_gp)
        r3.addWidget(self.btn_gp_ref)
        r3.addWidget(self.lbl_gp, 1)
        v.addWidget(g3)

        note = QLabel(
            'Klavye: W/S ileri-geri, A/D dön, boşluk = dur.\n'
            'Gamepad: sol çubuk Y ileri/geri, sağ çubuk (X/Y) dönüş, A = dur.\n'
            'Nav2 hedefi varken önce hedefi iptal et veya kontrolcüyü durdur.')
        note.setWordWrap(True)
        note.setStyleSheet('color:#9aa0aa;')
        v.addWidget(note)
        v.addStretch(1)
        self.teleop_tab = w
        self.tabs.addTab(w, 'Teleop')

    def build_param_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        inner = QTabWidget()
        live = QWidget()
        lv = QVBoxLayout(live)
        row = QHBoxLayout()
        self.param_nodes = QComboBox()
        self.param_nodes.setMinimumWidth(200)
        b_ref = QPushButton('Düğümleri yenile')
        b_ref.clicked.connect(self.refresh_param_nodes)
        b_get = QPushButton('Parametreleri al')
        b_get.clicked.connect(self.refresh_params)
        row.addWidget(QLabel('Düğüm:')); row.addWidget(self.param_nodes, 1)
        row.addWidget(b_ref); row.addWidget(b_get)
        lv.addLayout(row)
        self.param_filter = QLineEdit()
        self.param_filter.setPlaceholderText('filtre...')
        self.param_filter.textChanged.connect(self.filter_params)
        lv.addWidget(self.param_filter)
        self.param_table = QTableWidget(0, 3)
        self.param_table.setHorizontalHeaderLabels(['Parametre', 'Tip', 'Değer'])
        self.param_table.horizontalHeader().setStretchLastSection(True)
        self.param_table.setColumnWidth(0, 220)
        self.param_table.setColumnWidth(1, 70)
        lv.addWidget(self.param_table, 1)
        row2 = QHBoxLayout()
        b_set = QPushButton('Seçili satırı uygula')
        b_set.clicked.connect(self.apply_param_selected)
        b_all = QPushButton('Değişenleri uygula')
        b_all.clicked.connect(self.apply_params_changed)
        row2.addWidget(b_set); row2.addWidget(b_all)
        lv.addLayout(row2)
        lv.addWidget(QLabel('Canlı değişiklik kalıcı değil; dosyaya yazıp '
                            'yeniden başlat.'))
        inner.addTab(live, 'Canlı')

        files = QWidget()
        fv = QVBoxLayout(files)
        row = QHBoxLayout()
        self.cfg_combo = QComboBox()
        for name, path in CONFIG_FILES:
            self.cfg_combo.addItem(f'{name} — {os.path.relpath(path, ROOT)}', path)
        b_load = QPushButton('Yükle')
        b_load.clicked.connect(self.load_cfg)
        b_save = QPushButton('Doğrula + kaydet')
        b_save.clicked.connect(self.save_cfg)
        row.addWidget(self.cfg_combo, 1); row.addWidget(b_load); row.addWidget(b_save)
        fv.addLayout(row)
        self.cfg_edit = QPlainTextEdit()
        self.cfg_edit.setFont(QFont('Monospace', 9))
        fv.addWidget(self.cfg_edit, 1)
        inner.addTab(files, 'Dosyalar')
        v.addWidget(inner)
        self.tabs.addTab(w, 'Parametreler')

    def build_log_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        row = QHBoxLayout()
        self.chk_only_explore = QCheckBox('Sadece keşif/Nav2')
        b_clear = QPushButton('Temizle')
        b_clear.clicked.connect(lambda: self.log_edit.clear())
        b_save = QPushButton('Logu kaydet')
        b_save.clicked.connect(self.save_log)
        row.addWidget(self.chk_only_explore)
        row.addStretch(1)
        row.addWidget(b_clear); row.addWidget(b_save)
        v.addLayout(row)
        self.log_edit = QPlainTextEdit()
        self.log_edit.setReadOnly(True)
        self.log_edit.setMaximumBlockCount(2500)
        self.log_edit.setFont(QFont('Monospace', 9))
        v.addWidget(self.log_edit, 1)
        self.tabs.addTab(w, 'Log')

    # ------------------------------------------------------------ döngü
    def tick(self):
        if self.shutting_down or not rclpy.ok():
            return
        try:
            for _ in range(2):
                rclpy.spin_once(self.node, timeout_sec=0.0)
            self.node.update_tf()
            self.node.update_rates()
            self.drain_logs()
            self.drain_procs()
            self.refresh_status()
            self.check_stack_ready()
            self.update_lb_status()
            self.update_btick_status()
        except Exception as e:
            self.append_log(f'[hata] {e}')

    def check_stack_ready(self):
        if self.stack_ready or time.time() - self._stack_t < 1.0:
            return
        if self.stack_kind in ('explore', 'amcl'):
            if not self.launch_proc or not self.launch_proc.alive():
                return
        elif self.stack_kind == 'manual':
            sp = self.procs.get('slam')
            if sp is not None and not sp.alive():
                return
        else:
            return
        try:
            names = self.node.list_param_nodes()
        except Exception:
            names = []
        nav = any('bt_navigator' in n for n in names)
        if self.stack_kind == 'manual':
            if any('slam_toolbox' in n for n in names) \
                    and self.node.map_msg is not None:
                self.stack_ready = True
                self.lbl_stack.setText(
                    'Hazır: SLAM (Teleop ile sürüp harita çıkar)')
                self.start_lichtblick()
        elif self.stack_kind == 'explore':
            if nav and any('slam_toolbox' in n for n in names) \
                    and self.node.map_msg is not None:
                self.stack_ready = True
                self.lbl_stack.setText('Hazır: SLAM + Nav2. Keşif başlatılıyor...')
                self.apply_auto_speed()
                self.start_explore()
                self.start_lichtblick()
        else:
            if nav and any('amcl' in n for n in names) \
                    and self.node.map_msg is not None:
                self.stack_ready = True
                self.lbl_stack.setText('Hazır: AMCL + harita.')
                self.apply_auto_speed()
                self.start_lichtblick()

    def drain_logs(self):
        n = 0
        while n < 60:
            try:
                kind, data = self.node.log_q.popleft()
            except IndexError:
                break
            n += 1
            if kind == 'rosout':
                level, name, text = data
                if self.chk_only_explore.isChecked() and not any(
                        k in name for k in ('frontier_explorer', 'nav2',
                                            'bt_navigator', 'controller',
                                            'planner', 'slam_toolbox',
                                            'amcl', 'safety_watchdog')):
                    continue
                self.append_log(f'[{name}] {text}', level)
            else:
                self.append_log(f'[panel] {data}')

    def drain_procs(self):
        n = 0
        while n < 40:
            try:
                name, line = self.proc_q.get_nowait()
            except queue.Empty:
                break
            n += 1
            self.append_log(f'[{name}] {line}')
        for name in list(self.procs):
            p = self.procs[name]
            if not p.alive():
                self.append_log(f'[{name}] süreç kapandı')
                del self.procs[name]
                if name == 'localizer':
                    self.append_log('[panel] Global lokalizer durdu')
                if name == 'launch':
                    self.launch_proc = None
                    self.stack_ready = False
                    self.pending_explore = False
                    self.lbl_stack.setText('Durduruldu (launch kapandı)')
                if name == 'nav2':
                    self._nav2_restarting = False
                    self._nav2_apply_speed = False
                    self.btn_nav2_restart.setEnabled(True)
                    self.append_log('[nav2] süreç kapandı')
                if name == 'route':
                    self.lbl_graph.setText(
                        'Grafik rotası: bitti (Log sekmesine bak)')
                if name.startswith('map'):
                    self.refresh_maps()

    def append_log(self, text, level=None):
        color = LEVEL_COLOR.get(level, '#d0d0d0') if level else '#d0d0d0'
        safe = text.replace('&', '&amp;').replace('<', '&lt;')
        self.log_edit.appendHtml(f'<span style="color:{color}">{safe}</span>')

    def refresh_status(self):
        def _set(lbl, text):
            # Metin degismediyse repaint tetikleme (20 Hz'de gereksiz is).
            if lbl.text() != text:
                lbl.setText(text)

        ok = self.node.map_msg is not None
        dot = THEME['success'] if ok else THEME['danger']
        _set(self.lbl_ros,
             f'<span style="color:{dot};">●</span> '
             f'ROS: {"bağlı" if ok else "harita yok"}')
        if ok:
            i = self.node.map_msg.info
            _set(self.lbl_map, f'harita: {i.width}×{i.height}')
        _set(self.lbl_scan, f'tarama: {self.node.scan_hz:.1f} Hz')
        _set(self.lbl_clock,
             'saat: sim' if self.node.clock_seen else 'saat: gerçek')
        b = self.node.battery
        if b is not None and time.time() - self.node.battery_t < 5.0:
            v = float(b.voltage)
            if b.present and v >= 5.0:
                pct = float(b.percentage)
                if pct < 0.0:
                    pct = ((v - BATTERY_EMPTY_V) /
                           (BATTERY_FULL_V - BATTERY_EMPTY_V) * 100.0)
                pct = max(0.0, min(100.0, pct))
                if pct >= 30.0:
                    _c = THEME['success']
                elif pct >= 15.0:
                    _c = THEME['accent']
                else:
                    _c = THEME['danger']
                _set(self.lbl_batt,
                     f'<span style="color:{_c};">●</span> '
                     f'pil: %{pct:.0f} ({v:.2f} V)')
            elif v < 0.5:
                _set(self.lbl_batt,
                     f'<span style="color:{THEME["muted"]};">●</span> '
                     'pil: 12V kapalı')
            else:
                _set(self.lbl_batt,
                     f'<span style="color:{THEME["muted"]};">●</span> '
                     'pil: ölçüm yok')
        else:
            _set(self.lbl_batt, 'pil: -')
        if self.node.robot:
            x, y, yaw = self.node.robot
            _set(self.lbl_pose,
                 f'poz: ({x:.2f}, {y:.2f}) {math.degrees(yaw):.0f}°')

        now = time.time()
        if now - self._nodes_t > 2.0:
            self._nodes_t = now
            try:
                self._last_nodes = self.node.list_param_nodes()
            except Exception:
                self._last_nodes = []
            self.external_explorer = any(
                'frontier_explorer' in n for n in self._last_nodes)
        names = self._last_nodes
        own = 'explore' in self.procs and self.procs['explore'].alive()
        if own:
            _c = THEME['success']
            _set(self.lbl_explore,
                 f'<span style="color:{_c};">●</span> keşif: çalışıyor (panel)')
        elif self.external_explorer:
            _c = THEME['accent']
            _set(self.lbl_explore,
                 f'<span style="color:{_c};">●</span> keşif: dışarıdan çalışıyor')
        else:
            _c = THEME['muted']
            _set(self.lbl_explore,
                 f'<span style="color:{_c};">●</span> keşif: durduruldu')

        if self.launch_proc is not None and self.launch_proc.alive():
            state = 'hazır' if self.stack_ready else 'başlıyor'
            _c = THEME['success'] if self.stack_ready else THEME['accent']
            _set(self.lbl_launch_sb,
                 f'<span style="color:{_c};">●</span> '
                 f'launch: {self.launch_name} ({state})')
        else:
            _set(self.lbl_launch_sb, 'launch: -')

        if not self.sim:
            nav_ok = (any('controller_server' in n for n in names) and
                      any('bt_navigator' in n for n in names))
            nav_p = self.launch_proc
            if nav_ok:
                _c = THEME['success']
                _set(self.lbl_nav2,
                     f'<span style="color:{_c};">●</span> Nav2: aktif')
                if self._nav2_apply_speed:
                    self._nav2_apply_speed = False
                    self.apply_auto_speed()
            elif nav_p is not None and nav_p.alive():
                _c = THEME['accent']
                _set(self.lbl_nav2,
                     f'<span style="color:{_c};">●</span> '
                     'Nav2: başlatılıyor...')
            else:
                _c = THEME['muted']
                _set(self.lbl_nav2,
                     f'<span style="color:{_c};">●</span> Nav2: kapalı')

        if self.node.goal_active:
            d = ''
            if self.node.last_feedback is not None:
                try:
                    d = f' — kalan {self.node.last_feedback.distance_remaining:.2f} m'
                except Exception:
                    pass
            _set(self.lbl_goal,
                 f'<span style="color:{THEME["accent"]};">▶</span> '
                 f'hedef: aktif{d}')
        elif self.last_status:
            _set(self.lbl_goal, f'hedef: {self.last_status}')

    # ------------------------------------------------------------ olaylar
    def sim_server_alive(self):
        try:
            return subprocess.run(
                ['pgrep', '-f', r'gz sim .* -s'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ).returncode == 0
        except Exception:
            return False

    def gazebo_gui_alive(self):
        if ('gz_gui' in self.procs
                and self.procs['gz_gui'].alive()):
            return True
        try:
            return subprocess.run(
                ['pgrep', '-f', r'gz sim -g'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            ).returncode == 0
        except Exception:
            return False

    def start_gazebo_gui(self):
        if self.gazebo_gui_alive():
            self.append_log('[gz] Gazebo GUI zaten açık')
            return
        if not self.sim_server_alive():
            self.append_log(
                '[gz] Gazebo server yok; önce simülasyonu başlat')
            return
        cmd = ['bash', '-lc',
               'source /opt/ros/jazzy/setup.bash && '
               'exec gz sim -g --force-version 8']
        self.procs['gz_gui'] = Proc('gz_gui', cmd, ROOT, self.proc_q)
        self.append_log('[gz] Gazebo GUI başlatılıyor (server’a bağlanıyor)')

    def stop_gazebo_gui(self):
        p = self.procs.pop('gz_gui', None)
        if p is not None:
            p.stop()
            self.append_log('[gz] Gazebo GUI kapatıldı')
            return
        try:
            subprocess.run(['pkill', '-f', 'gz sim -g'],
                           stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)
            self.append_log('[gz] harici Gazebo GUI kapatıldı')
        except Exception as e:
            self.append_log(f'[gz] kapatma hatası: {e}')

    def apply_auto_speed(self):
        val = float(self.sp_auto_speed.value())
        try:
            names = self.node.list_param_nodes()
        except Exception:
            names = []
        if not any('controller_server' in n for n in names):
            self.append_log('[hız] Nav2 controller yok; hazır olunca uygulanacak')
            return
        self.node.set_param('controller_server',
                            'FollowPath.desired_linear_vel', val)
        self.node.set_speed_limit(val)
        self.append_log(f'[hız] Otonom hız: {val:.2f} m/s')

    def gamepad_init(self):
        try:
            import pygame
        except Exception as e:
            self.lbl_gp.setText('Gamepad: pygame yok')
            self.append_log(f'[gamepad] pygame yok: {e}')
            return False
        try:
            pygame.init()
            pygame.joystick.init()
            self._pg = pygame
            if pygame.joystick.get_count() == 0:
                self.gp = None
                self.lbl_gp.setText('Gamepad: bulunamadı (bağla + Yenile)')
                return False
            self.gp = pygame.joystick.Joystick(0)
            self.gp.init()
            self.gp_name = self.gp.get_name()
            self.lbl_gp.setText(f'Gamepad: {self.gp_name}')
            self.append_log(f'[gamepad] {self.gp_name}')
            return True
        except Exception as e:
            self.gp = None
            self.lbl_gp.setText('Gamepad: hata')
            self.append_log(f'[gamepad] hata: {e}')
            return False

    def gamepad_toggle(self):
        if self.gp is None:
            if not self.gamepad_init():
                return
            self.gamepad_enabled = True
        elif self.gamepad_enabled:
            self.gamepad_enabled = False
            self.node.cmd_pub.publish(Twist())
        else:
            self.gamepad_enabled = True
        self.btn_gp.setText('Durdur' if self.gamepad_enabled else 'Başlat')
        self.lbl_gp.setText(
            f'Gamepad: {self.gp_name or "-"} ' +
            ('etkin' if self.gamepad_enabled else 'durduruldu'))

    def gamepad_refresh(self):
        if self.gp is not None:
            try:
                self.gp.quit()
            except Exception:
                pass
            self.gp = None
        if self._pg is not None:
            try:
                self._pg.joystick.quit()
            except Exception:
                pass
        self.gamepad_enabled = False
        self.btn_gp.setText('Başlat')
        self.gamepad_init()

    def gamepad_read(self):
        pg = self._pg
        if pg is None or self.gp is None:
            return 0.0, 0.0, False
        try:
            for ev in pg.event.get():
                if ev.type == pg.JOYBUTTONDOWN and getattr(ev, 'button', -1) == 0:
                    return 0.0, 0.0, True
            pg.event.pump()
            n = self.gp.get_numaxes()
            ly = self.gp.get_axis(1) if n > 1 else 0.0
            # PS4: sag cubuk X = eksen 2, Xbox: eksen 3.
            # Hangisi daha cok hareket ettiyse onu kullan.
            rx = 0.0
            if n > 3:
                a2 = self.gp.get_axis(2)
                a3 = self.gp.get_axis(3)
                rx = a2 if abs(a2) >= abs(a3) else a3
            elif n > 2:
                rx = self.gp.get_axis(2)
            elif n > 0:
                rx = self.gp.get_axis(0)
            dead = 0.12
            ly = 0.0 if abs(ly) < dead else ly
            rx = 0.0 if abs(rx) < dead else rx
            return (-ly * self.sp_lin.value(),
                    -rx * self.sp_ang.value(), False)
        except Exception:
            return 0.0, 0.0, False

    def show_explore_help(self):
        dlg = QDialog(self)
        dlg.setWindowTitle('Keşif parametreleri')
        dlg.resize(720, 560)
        lay = QVBoxLayout(dlg)
        txt = QTextBrowser()
        txt.setHtml(EXPLORE_HELP)
        lay.addWidget(txt)
        b = QPushButton('Kapat')
        b.clicked.connect(dlg.accept)
        lay.addWidget(b)
        dlg.exec_()

    def on_mode_changed(self, *args):
        mode = self.cmb_mode.currentData()
        explore = mode == 'explore'
        manual = mode == 'manual'
        self.cmb_map.setEnabled(mode == 'amcl')
        self.grp_explore.setVisible(explore)
        if manual:
            self.btn_start.setText('Teleop SLAM başlat')
        elif explore:
            self.btn_start.setText('Keşif başlat')
        else:
            self.btn_start.setText('Harita ile başlat')

    def on_map(self, msg):
        pass

    def on_amcl(self, pose):
        x, y, yaw = pose
        self.lbl_amcl.setText(f'AMCL: ({x:.2f}, {y:.2f}) {math.degrees(yaw):.0f}°')

    def on_explore_status(self, text):
        self.append_log(f'[keşif] {text}')

    def on_feedback(self, fb):
        pass

    def on_goal_done(self, ok):
        self.last_status = 'başarılı' if ok else 'başarısız'

    def selected_route_index(self, create=False):
        i = self.route_table.currentRow()
        if 0 <= i < len(self.route_segments):
            return i
        if create:
            if not self.route_segments:
                self.add_route_segment()
                return 0
            i = len(self.route_segments) - 1
            self.route_table.selectRow(i)
            return i
        return -1

    def add_route_segment(self):
        self.route_segments.append(
            {'points': [], 'speed': 0.30, 'pause': 0.0})
        self.refresh_route_table(select=len(self.route_segments) - 1)
        self.append_log(f'[rota] segment {len(self.route_segments)} eklendi')

    def refresh_route_table(self, select=None):
        self._route_table_fill = True
        self.route_table.setRowCount(0)
        for idx, seg in enumerate(self.route_segments):
            r = self.route_table.rowCount()
            self.route_table.insertRow(r)
            it0 = QTableWidgetItem(str(idx + 1))
            it0.setFlags(Qt.ItemIsEnabled)
            it1 = QTableWidgetItem(str(len(seg['points'])))
            it1.setFlags(Qt.ItemIsEnabled)
            it2 = QTableWidgetItem(f"{seg['speed']:.2f}")
            it3 = QTableWidgetItem(f"{seg['pause']:.1f}")
            self.route_table.setItem(r, 0, it0)
            self.route_table.setItem(r, 1, it1)
            self.route_table.setItem(r, 2, it2)
            self.route_table.setItem(r, 3, it3)
        if select is not None and 0 <= select < self.route_table.rowCount():
            self.route_table.selectRow(select)
        self._route_table_fill = False
        if not self.route_segments:
            self.lbl_route.setText('Rota: boş')
        self.refresh_route_markers()
        self.refresh_point_editor()
        if self._route_ready and not self._route_loading:
            self.save_auto_route()

    def refresh_point_editor(self):
        i = self.selected_route_index()
        n = (len(self.route_segments[i]['points'])
             if 0 <= i < len(self.route_segments) else 0)
        self.cmb_pt.blockSignals(True)
        self.cmb_pt.clear()
        for k in range(n):
            self.cmb_pt.addItem(str(k + 1))
        self.cmb_pt.blockSignals(False)
        self.cmb_pt.setEnabled(n > 0)
        self.sp_px.setEnabled(n > 0)
        self.sp_py.setEnabled(n > 0)
        if n > 0:
            self.cmb_pt.setCurrentIndex(0)
            self.load_point_editor()

    def load_point_editor(self):
        i = self.selected_route_index()
        k = self.cmb_pt.currentIndex()
        if not (0 <= i < len(self.route_segments)):
            return
        pts = self.route_segments[i]['points']
        if 0 <= k < len(pts):
            self.sp_px.setValue(float(pts[k][0]))
            self.sp_py.setValue(float(pts[k][1]))

    def apply_point_editor(self):
        i = self.selected_route_index()
        k = self.cmb_pt.currentIndex()
        if not (0 <= i < len(self.route_segments)):
            return
        pts = self.route_segments[i]['points']
        if not (0 <= k < len(pts)):
            return
        pts[k] = (float(self.sp_px.value()), float(self.sp_py.value()))
        self.save_auto_route()
        self.publish_curve(i, check=True)
        self.refresh_route_markers()
        self.start_plan_preview(i)
        self.append_log(
            f'[rota] segment {i + 1}, nokta {k + 1} → '
            f'({pts[k][0]:.2f}, {pts[k][1]:.2f})')

    def refresh_route_markers(self):
        i = self.selected_route_index()
        if i < 0 or i >= len(self.route_segments):
            self.node.set_route_markers(-1, [])
        else:
            self.node.set_route_markers(i, self.route_segments[i]['points'])

    def on_route_marker(self, event, seg_i, idx, x, y):
        if self.route_running:
            self.lbl_route.setText('Rota çalışıyor — noktalar kilitli')
            return
        if not (0 <= seg_i < len(self.route_segments)):
            return
        seg = self.route_segments[seg_i]
        if not (0 <= idx < len(seg['points'])):
            return
        seg['points'][idx] = (float(x), float(y))
        if self._route_ready:
            self.save_auto_route()
        self.publish_curve(seg_i, check=True)
        if event == InteractiveMarkerFeedback.MOUSE_UP:
            if seg_i == self.selected_route_index():
                self.refresh_route_markers()
            self.start_plan_preview(seg_i)
        elif event == InteractiveMarkerFeedback.POSE_UPDATE:
            self.lbl_route.setText(
                f'Rota: segment {seg_i + 1}, nokta {idx + 1} → '
                f'({x:.2f}, {y:.2f})')

    def on_route_edge(self, event, seg_i, gap, x, y):
        """Yay tutamacı: bırakınca araya yeni via noktası ekler."""
        if self.route_running:
            self.lbl_route.setText('Rota çalışıyor — yay kilitli')
            return
        if not (0 <= seg_i < len(self.route_segments)):
            return
        seg = self.route_segments[seg_i]
        if not (0 <= gap < len(seg['points']) - 1):
            return
        if event == InteractiveMarkerFeedback.MOUSE_UP:
            seg['points'].insert(gap + 1, (float(x), float(y)))
            self.save_auto_route()
            self.refresh_route_table(select=seg_i)
            self.preview_route(seg_i)
            self.start_plan_preview(seg_i)
            self.append_log(
                f'[rota] segment {seg_i + 1}: yay noktası eklendi '
                f'({x:.2f}, {y:.2f})')
            return
        if event == InteractiveMarkerFeedback.POSE_UPDATE:
            tmp = dict(seg)
            pts = list(seg['points'])
            pts.insert(gap + 1, (float(x), float(y)))
            tmp['points'] = pts
            path = self.build_route_path(tmp)
            if path is not None:
                self.node.route_pub.publish(path)
                self.lbl_route.setText(
                    f'Rota: segment {seg_i + 1} yay çekiliyor → '
                    f'({x:.2f}, {y:.2f})')

    def on_route_item_changed(self, item):
        if self._route_table_fill:
            return
        r, c = item.row(), item.column()
        if not (0 <= r < len(self.route_segments)):
            return
        seg = self.route_segments[r]
        try:
            if c == 2:
                seg['speed'] = max(0.05, min(0.60, float(item.text())))
            elif c == 3:
                seg['pause'] = max(0.0, float(item.text()))
        except Exception:
            pass
        self.refresh_route_table(select=r)

    def on_route_selected(self):
        i = self.selected_route_index()
        if i >= 0:
            seg = self.route_segments[i]
            self.refresh_route_markers()
            self.refresh_point_editor()
            self.lbl_route.setText(
                f'Rota: segment {i+1}, {len(seg["points"])} nokta')
            self.preview_route(i)

    def remove_route_segment(self):
        i = self.selected_route_index()
        if i < 0:
            return
        self.route_segments.pop(i)
        self.refresh_route_table(select=min(i, len(self.route_segments) - 1))
        self.preview_route(self.selected_route_index())

    def undo_route_point(self):
        i = self.selected_route_index()
        if i < 0 or not self.route_segments[i]['points']:
            return
        self.route_segments[i]['points'].pop()
        self.refresh_route_table(select=i)
        self.preview_route(i)

    def clear_route(self):
        self.route_segments = []
        self.refresh_route_table()
        self.lbl_route.setText('Rota: boş')

    def on_clicked_point(self, msg):
        if self.route_running:
            self.lbl_route.setText('Rota çalışıyor — yeni nokta eklenemez')
            return
        # Publish Point her zaman rotaya eklenir; sekmeyi de öne getir
        if self.tabs.currentWidget() is not self.route_tab:
            self.tabs.setCurrentWidget(self.route_tab)
        i = self.selected_route_index(create=True)
        if i < 0:
            return
        seg = self.route_segments[i]
        seg['points'].append((float(msg.point.x), float(msg.point.y)))
        self.refresh_route_table(select=i)
        self.preview_route(i)
        self.append_log(
            f'[rota] segment {i+1}, nokta {len(seg["points"])}: '
            f'({msg.point.x:.2f}, {msg.point.y:.2f})')

    def _sample_segment(self, pts):
        out = []
        if len(pts) == 2:
            (x0, y0), (x1, y1) = pts[0], pts[1]
            L = math.hypot(x1 - x0, y1 - y0)
            n = max(2, int(L / 0.05))
            for k in range(n + 1):
                t = k / n
                out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
            return out
        for i in range(len(pts) - 1):
            p0 = pts[max(i - 1, 0)]
            p1 = pts[i]
            p2 = pts[i + 1]
            p3 = pts[min(i + 2, len(pts) - 1)]
            L = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            n = max(4, int(L / 0.05))
            for k in range(n):
                t = k / n
                t2 = t * t
                t3 = t2 * t
                x = 0.5 * (2 * p1[0] + (-p0[0] + p2[0]) * t
                           + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2
                           + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3)
                y = 0.5 * (2 * p1[1] + (-p0[1] + p2[1]) * t
                           + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2
                           + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3)
                out.append((x, y))
        out.append((pts[-1][0], pts[-1][1]))
        return out

    def build_route_path(self, seg):
        pts = seg.get('points', [])
        if len(pts) < 2:
            return None
        samples = self._sample_segment(pts)
        if len(samples) < 2:
            return None
        path = RosPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.node.get_clock().now().to_msg()
        for i, (x, y) in enumerate(samples):
            if i < len(samples) - 1:
                yaw = math.atan2(samples[i + 1][1] - y,
                                 samples[i + 1][0] - x)
            else:
                yaw = math.atan2(y - samples[i - 1][1],
                                 x - samples[i - 1][0])
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            qx, qy, qz, qw = yaw_to_quat(yaw)
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            path.poses.append(ps)
        return path

    @staticmethod
    def route_length(path):
        L = 0.0
        for k in range(1, len(path.poses)):
            L += math.hypot(
                path.poses[k].pose.position.x
                - path.poses[k - 1].pose.position.x,
                path.poses[k].pose.position.y
                - path.poses[k - 1].pose.position.y)
        return L

    def publish_curve(self, i, check=False):
        """Catmull-Rom eğrisini yayınla; istenirse engel kontrolü yap."""
        if not (0 <= i < len(self.route_segments)):
            return None
        seg = self.route_segments[i]
        path = self.build_route_path(seg)
        if path is None:
            self.lbl_route.setText(
                f'Rota: segment {i+1} için en az 2 nokta gerekli')
            return None
        self.node.route_pub.publish(path)
        if check:
            coll = self.node.path_collision(path)
            if coll is not None:
                self.lbl_route.setText(
                    f'Rota: segment {i+1} DUVARDAN GEÇİYOR '
                    f'({coll[0]:.2f}, {coll[1]:.2f}) — '
                    '“Engelden kaçın” açık olmalı')
            else:
                self.lbl_route.setText(
                    f'Rota: segment {i+1}, {len(seg["points"])} nokta, '
                    f'{self.route_length(path):.1f} m, '
                    f'hız {seg["speed"]:.2f}, '
                    f'duraklama {seg["pause"]:.1f} s')
        return path

    def preview_route(self, i=None):
        if i is None:
            i = self.selected_route_index()
        if i is None or i < 0 or i >= len(self.route_segments):
            return
        seg = self.route_segments[i]
        path = self.build_route_path(seg)
        if path is None:
            self.lbl_route.setText(
                f'Rota: segment {i+1} için en az 2 nokta gerekli')
            return
        self.node.route_pub.publish(path)
        coll = self.node.path_collision(path)
        if coll is not None:
            self.lbl_route.setText(
                f'Rota: segment {i+1} DUVARDAN GEÇİYOR '
                f'({coll[0]:.2f}, {coll[1]:.2f}) — '
                '“Engelden kaçın” açık olmalı')
        else:
            self.lbl_route.setText(
                f'Rota: segment {i+1}, {len(seg["points"])} nokta, '
                f'{self.route_length(path):.1f} m, '
                f'hız {seg["speed"]:.2f}, duraklama {seg["pause"]:.1f} s')
        if self.chk_avoid.isChecked():
            self.start_plan_preview(i)

    def plan_points(self, pts, done):
        """Kontrol noktaları arasını Nav2 planlayıcısıyla birleştir."""
        acc = []

        def leg(k):
            if k >= len(pts) - 1:
                p = RosPath()
                p.header.frame_id = 'map'
                p.header.stamp = self.node.get_clock().now().to_msg()
                p.poses = acc
                done(p if acc else None)
                return

            def cb(ok, leg_path):
                if not ok or leg_path is None or not leg_path.poses:
                    done(None)
                    return
                acc.extend(leg_path.poses[1:] if acc else leg_path.poses)
                leg(k + 1)

            self.node.plan_leg(pts[k], pts[k + 1], cb)

        leg(0)

    def start_plan_preview(self, i):
        if not (0 <= i < len(self.route_segments)):
            return
        pts = self.route_segments[i]['points']
        if len(pts) < 2:
            return
        self._plan_token += 1
        token = self._plan_token
        self.lbl_route.setText(f'Rota: segment {i+1} planlanıyor...')
        self.plan_points(list(pts), lambda p: self.on_planned_preview(
            i, token, p))

    def on_planned_preview(self, i, token, path):
        if token != self._plan_token:
            return
        if not (0 <= i < len(self.route_segments)):
            return
        if path is None:
            self.publish_curve(i, check=True)
            self.lbl_route.setText(
                self.lbl_route.text() + ' — planlayıcı başarısız')
            return
        self.lbl_route.setText(f'Rota: segment {i+1} düzeltiliyor...')
        self.node.smooth_path(
            path, lambda ok, sp, why: self.on_smoothed_preview(
                i, token, path, ok, sp, why))

    def on_smoothed_preview(self, i, token, raw, ok, sp, why):
        if token != self._plan_token:
            return
        if not (0 <= i < len(self.route_segments)):
            return
        use = sp if ok else raw
        self.node.route_pub.publish(use)
        seg = self.route_segments[i]
        tag = 'planlayıcı+smoother' if ok else 'planlayıcı'
        txt = (f'Rota: segment {i+1} ({tag}), '
               f'{self.route_length(use):.1f} m, '
               f'hız {seg["speed"]:.2f}, duraklama {seg["pause"]:.1f} s')
        if not ok and why not in ('', 'smoother yok'):
            txt += f' ⚠ smoother: {why}'
        coll = self.node.path_collision(use)
        if coll is not None:
            txt += f' ⚠ engel ({coll[0]:.2f}, {coll[1]:.2f})'
        self.lbl_route.setText(txt)

    def reload_route_graph(self):
        path = os.path.join(PKG, 'routes', 'active.geojson')
        if self.node.reload_route_graph(path):
            self.append_log(f'[rota] grafik yeniden yükleniyor: {path}')

    def route_data(self):
        return {
            'frame': 'map',
            'loop': int(self.sp_loop.value()),
            'segments': [
                {'points': [[float(x), float(y)] for x, y in s['points']],
                 'speed': float(s['speed']), 'pause': float(s['pause'])}
                for s in self.route_segments],
        }

    def save_auto_route(self):
        try:
            os.makedirs(os.path.dirname(AUTO_ROUTE), exist_ok=True)
            with open(AUTO_ROUTE, 'w', encoding='utf-8') as f:
                yaml.safe_dump(self.route_data(), f,
                               allow_unicode=True, sort_keys=False)
        except Exception:
            pass

    def load_auto_route(self):
        if not os.path.isfile(AUTO_ROUTE):
            self._route_ready = True
            return
        try:
            with open(AUTO_ROUTE, encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            segs = []
            for s in data.get('segments', []):
                segs.append({
                    'points': [(float(p[0]), float(p[1]))
                               for p in s.get('points', [])],
                    'speed': float(s.get('speed', 0.30)),
                    'pause': float(s.get('pause', 0.0))})
            self._route_loading = True
            self.route_segments = segs
            self.sp_loop.setValue(int(data.get('loop', 1)))
            self.refresh_route_table(select=0 if segs else None)
            self._route_loading = False
            self._route_ready = True
            if segs:
                self.append_log(
                    f'[rota] son rota yüklendi ({len(segs)} segment)')
        except Exception as e:
            self._route_loading = False
            self._route_ready = True
            self.append_log(f'[rota] otomatik yükleme hatası: {e}')

    def save_route(self):
        d = os.path.join(ROOT, 'routes')
        os.makedirs(d, exist_ok=True)
        path, _ = QFileDialog.getSaveFileName(
            self, 'Rota kaydet', os.path.join(d, 'rota'),
            'Rota (*.yaml)')
        if not path:
            return
        if not path.endswith('.yaml'):
            path += '.yaml'
        data = {
            'frame': 'map',
            'loop': int(self.sp_loop.value()),
            'segments': [
                {'points': [[float(x), float(y)] for x, y in s['points']],
                 'speed': float(s['speed']), 'pause': float(s['pause'])}
                for s in self.route_segments],
        }
        try:
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
            self.save_auto_route()
            self.append_log(f'[rota] kaydedildi: {path}')
        except Exception as e:
            QMessageBox.critical(self, 'Rota', f'Kaydetme hatası: {e}')

    def load_route(self):
        d = os.path.join(ROOT, 'routes')
        path, _ = QFileDialog.getOpenFileName(
            self, 'Rota yükle', d if os.path.isdir(d) else ROOT,
            'Rota (*.yaml)')
        if not path:
            return
        try:
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f)
            segs = []
            for s in data.get('segments', []):
                pts = [(float(p[0]), float(p[1]))
                       for p in s.get('points', [])]
                segs.append({'points': pts,
                             'speed': float(s.get('speed', 0.30)),
                             'pause': float(s.get('pause', 0.0))})
            self.route_segments = segs
            self.sp_loop.setValue(int(data.get('loop', 1)))
            self.refresh_route_table(select=0 if segs else None)
            self.append_log(f'[rota] yüklendi: {path}')
        except Exception as e:
            QMessageBox.critical(self, 'Rota', f'Yükleme hatası: {e}')

    def start_route(self):
        if self.route_running:
            return
        if not any(len(s['points']) >= 2 for s in self.route_segments):
            QMessageBox.information(
                self, 'Rota', 'En az 2 noktalı bir segment gerekli.')
            return
        self.route_running = True
        self.route_loop_n = int(self.sp_loop.value())
        self.route_loop_i = 0
        self.route_seg_i = 0
        self._route_pending_path = None
        self.lbl_route.setText('Rota: başlıyor...')
        self.append_log('[rota] çalıştır')
        QTimer.singleShot(200, self.run_route_segment)

    def run_route_segment(self):
        if not self.route_running or self.shutting_down or not rclpy.ok():
            return
        segs = self.route_segments
        while (self.route_seg_i < len(segs)
               and len(segs[self.route_seg_i]['points']) < 2):
            self.route_seg_i += 1
        if self.route_seg_i >= len(segs):
            self.route_loop_i += 1
            if (self.route_loop_n != 0
                    and self.route_loop_i >= self.route_loop_n):
                self.route_stop('Rota: tamamlandı', '[rota] tamamlandı')
                return
            self.route_seg_i = 0
            while (self.route_seg_i < len(segs)
                   and len(segs[self.route_seg_i]['points']) < 2):
                self.route_seg_i += 1
            if self.route_seg_i >= len(segs):
                self.route_stop('Rota: geçerli segment yok')
                return
            self.append_log(f'[rota] döngü {self.route_loop_i + 1}')
        seg = segs[self.route_seg_i]
        if self.chk_avoid.isChecked():
            self.lbl_route.setText(
                f'Rota: segment {self.route_seg_i + 1} planlanıyor...')
            self.plan_points(list(seg['points']),
                             lambda p: self.after_plan_exec(seg, p))
        else:
            self.after_plan_exec(seg, self.build_route_path(seg))

    def after_plan_exec(self, seg, path):
        if not self.route_running:
            return
        if path is None:
            self.route_stop('Rota: segment yolu üretilemedi',
                            '[rota] yol üretilemedi; durduruldu')
            return
        self.lbl_route.setText(
            f'Rota: segment {self.route_seg_i + 1} düzeltiliyor...')
        self.node.smooth_path(
            path, lambda ok, sp, why: self._route_exec(
                seg,
                sp if ok else (path if why == 'smoother yok' else None),
                None if (ok or why == 'smoother yok') else why))

    def route_stop(self, text, log=None):
        self.route_running = False
        self.node.set_speed_limit(float(self.sp_auto_speed.value()))
        self.lbl_route.setText(text)
        if log:
            self.append_log(log)

    def _route_exec(self, seg, path, smooth_err=None):
        if not self.route_running:
            return
        if smooth_err:
            self.route_stop(
                f'Rota: smoother hatası — {smooth_err}',
                f'[rota] smoother hatası: {smooth_err}')
            return
        if path is None or len(path.poses) < 2:
            self.route_stop(
                'Rota: segment yolu üretilemedi (planlayıcı/engel)',
                '[rota] yol üretilemedi; durduruldu')
            return
        coll = self.node.path_collision(path)
        if coll is not None:
            self.route_stop(
                f'Rota: engel ({coll[0]:.2f}, {coll[1]:.2f})',
                '[rota] rota engelden geçiyor; durduruldu')
            return
        speed = float(seg['speed'])
        self.node.set_speed_limit(speed)
        self.node.route_pub.publish(path)
        self._route_pending_path = path
        self._route_pending_seg = seg
        loop_txt = ('/' + str(self.route_loop_n)
                    if self.route_loop_n else ' (sonsuz)')
        self.lbl_route.setText(
            f'Rota: tur {self.route_loop_i + 1}{loop_txt}, '
            f'segment {self.route_seg_i + 1}/'
            f'{len(self.route_segments)}, hız {speed:.2f}')
        first = seg['points'][0]
        robot = self.node.robot
        if (robot is not None and
                math.hypot(first[0] - robot[0],
                           first[1] - robot[1]) > 0.6):
            self.lbl_route.setText(
                'Rota: başlangıca bağlantı planlanıyor...')
            self.append_log('[rota] ilk-mil bağlantı yolu planlanıyor')
            self.node.plan_leg(
                (robot[0], robot[1]), (first[0], first[1]),
                lambda ok, leg: self._first_mile_done(path, ok, leg))
            return
        self._route_follow_segment(path)

    def _first_mile_done(self, path, ok, leg):
        if not self.route_running:
            return
        if not ok or leg is None or len(leg.poses) < 2:
            self.route_stop('Rota: başlangıca bağlantı planlanamadı',
                            '[rota] ilk-mil planı başarısız')
            return
        combined = RosPath()
        combined.header.frame_id = 'map'
        combined.header.stamp = self.node.get_clock().now().to_msg()
        combined.poses = list(leg.poses) + list(path.poses[1:])
        self.lbl_route.setText('Rota: bağlantı düzeltiliyor...')
        self.node.smooth_path(
            combined,
            lambda ok2, sp2, why2: self._first_mile_follow(
                combined, ok2, sp2, why2))

    def _first_mile_follow(self, raw, ok, sp, why):
        if not self.route_running:
            return
        if ok:
            self.node.route_pub.publish(sp)
            self._route_follow_segment(sp)
        elif why == 'smoother yok':
            self.node.route_pub.publish(raw)
            self._route_follow_segment(raw)
        else:
            self.route_stop(f'Rota: smoother hatası — {why}',
                            f'[rota] ilk-mil smoother: {why}')

    def _route_nav_done(self, ok):
        if not self.route_running:
            return
        if not ok:
            self.route_running = False
            self.lbl_route.setText(
                'Rota: segment başlangıcına ulaşılamadı')
            self.append_log('[rota] başlangıç başarısız')
            return
        if self._route_pending_path is not None:
            self._route_follow_segment(self._route_pending_path)

    def _route_follow_segment(self, path):
        if not self.route_running:
            return
        self.append_log(f'[rota] FollowPath ({len(path.poses)} nokta)')
        if not self.node.send_follow_path(path,
                                          done=self._route_follow_done):
            self.route_running = False
            self.lbl_route.setText('Rota: FollowPath sunucusu yok')

    def _route_follow_done(self, ok):
        if not self.route_running:
            return
        if not ok:
            why = getattr(self.node, 'last_follow_error', '') or 'abort'
            self.route_stop(f'Rota: segment başarısız — {why}',
                            f'[rota] segment başarısız: {why}')
            return
        seg = (self.route_segments[self.route_seg_i]
               if 0 <= self.route_seg_i < len(self.route_segments) else None)
        self.route_seg_i += 1
        pause = max(0.0, float(seg['pause'])) if seg else 0.0
        if pause > 0.0:
            self.lbl_route.setText(f'Rota: {pause:.1f} s duraklama...')
            QTimer.singleShot(int(pause * 1000), self.run_route_segment)
        else:
            self.run_route_segment()

    def stop_route(self):
        self.route_running = False
        self.node.set_speed_limit(float(self.sp_auto_speed.value()))
        self.node.cancel_all()
        self.node.cancel_follow()
        self.lbl_route.setText('Rota: durduruldu')
        self.append_log('[rota] durduruldu')

    def on_follow_feedback(self, fb):
        try:
            self.lbl_route.setText(
                f'Rota: kalan {fb.distance_to_goal:.2f} m, '
                f'hız {fb.speed:.2f} m/s')
        except Exception:
            pass

    def on_tab_changed(self, idx):
        if self.tabs.currentWidget() is not self.teleop_tab:
            self.teleop_stop()

    def changeEvent(self, ev):
        if ev.type() == QEvent.WindowDeactivate:
            self.teleop_stop()
        super().changeEvent(ev)

    def send_numeric_goal(self):
        self.node.send_goal(self.sp_wx.value(), self.sp_wy.value(),
                            math.radians(self.sp_wyaw.value()))

    def send_initial_pose(self):
        self.node.initial_pose(self.sp_ix.value(), self.sp_iy.value(),
                               math.radians(self.sp_iyaw.value()))

    def go_home(self):
        self.node.send_goal(0.0, 0.0, 0.0)

    # ------------------------------------------------------------ stack
    def start_stack(self):
        if not self.sim:
            self.start_real_stack()
            return
        mode = self.cmb_mode.currentData()
        if mode == 'amcl' and not self.cmb_map.currentData():
            QMessageBox.warning(self, 'Harita yok',
                                'Harita dosyası yok; Keşif modunu kullan.')
            return
        # Her Başlat temiz bir sim/launch ile başlasın: eski sim/explorer varsa temizle
        self.stop_stack(clean=True)
        self.node.map_msg = None
        self.last_status = ''
        self.stack_kind = mode
        self.pending_explore = (mode == 'explore')
        self.stack_ready = False
        self.lichtblick_started = False
        self._stack_t = time.time()
        rviz_flag = 'true' if self.viz == 'rviz' else 'false'
        if mode in ('explore', 'manual'):
            cmd = ['ros2', 'launch', 'ctbot', 'slam_bringup.launch.py',
                   'gui:=false', f'rviz:={rviz_flag}']
            txt = ('Keşif (SLAM)' if mode == 'explore'
                   else 'Teleop SLAM (SLAM)')
        else:
            mp = self.cmb_map.currentData()
            cmd = ['ros2', 'launch', 'ctbot', 'bringup.launch.py',
                   f'map:={mp}', 'gui:=false', f'rviz:={rviz_flag}']
            txt = f'Harita ({os.path.basename(mp)})'
        self.launch_proc = Proc('launch', cmd, ROOT, self.proc_q)
        self.procs['launch'] = self.launch_proc
        self.launch_name = txt
        self.lbl_stack.setText(f'Başlatılıyor: {txt}...')
        self.append_log('[launch] ' + ' '.join(cmd))
        self.append_log(f'[viz] {self.viz}')

    def start_real_bringup(self):
        """URDF (/robot_description) + odom/base_link TF ağacını başlat.
        Pi'de sadece agent+LiDAR olmalı; odom TF ve URDF PC tarafında."""
        if self.sim or self.shutting_down:
            return
        p = self.procs.get('bringup')
        if p is not None and p.alive():
            return
        try:
            nodes = [n for n, _ in self.node.get_node_names_and_namespaces()]
        except Exception:
            nodes = []
        if any('robot_state_publisher' in n for n in nodes):
            self.append_log('[bringup] robot_state_publisher mevcut; kullanılıyor')
            return
        cmd = ['ros2', 'launch', 'ctbot', 'real_bringup.launch.py']
        self.procs['bringup'] = Proc('bringup', cmd, ROOT, self.proc_q)
        self.append_log('[launch] ' + ' '.join(cmd))

    def start_real_stack(self):
        """Gerçek robot: PC'de SLAM/AMCL + Nav2 (+ Keşif'te explorer)."""
        if self.sim:
            return
        mode = self.cmb_mode.currentData()
        mp = self.cmb_map.currentData()
        if mode == 'amcl' and not mp:
            QMessageBox.warning(
                self, 'Harita yok',
                'Harita YAML seçilmedi. Ana → Dosya... ile haritayı seç.')
            return
        self.stop_real_stack()
        try:
            names0 = self.node.list_param_nodes()
        except Exception:
            names0 = []
        if mode == 'amcl' and any('slam_toolbox' in n for n in names0):
            QMessageBox.warning(
                self, 'SLAM çalışıyor',
                'Harita (AMCL) modu için çalışan SLAM’i kapat.\n'
                'Aksi halde map→odom çakışır (Pi tarafında SLAM açıksa '
                'orada da durdur).')
            return
        self.node.map_msg = None
        self.last_status = ''
        self.stack_kind = mode
        self.pending_explore = (mode == 'explore')
        self.stack_ready = False
        self.lichtblick_started = False
        self._stack_t = time.time()
        self._nav2_restarting = False
        self._nav2_apply_speed = False
        self.btn_nav2_restart.setEnabled(True)
        self.start_real_bringup()

        if mode in ('explore', 'manual'):
            if any('slam_toolbox' in n for n in names0):
                self.append_log('[stack] Mevcut SLAM kullanılıyor')
            else:
                params = os.path.join(PKG, 'config', 'real_slam.yaml')
                slam_cmd = [
                    'ros2', 'launch', 'slam_toolbox',
                    'online_async_launch.py',
                    'use_sim_time:=false',
                    f'slam_params_file:={params}',
                ]
                self.procs['slam'] = Proc('slam', slam_cmd, ROOT,
                                          self.proc_q)
                self.append_log('[launch] ' + ' '.join(slam_cmd))
            if mode == 'manual':
                self.launch_name = 'Gerçek Teleop SLAM'
                self.lbl_stack.setText('Başlatılıyor: Teleop SLAM...')
                self.append_log(
                    '[stack] SLAM başlatıldı; Teleop/gamepad ile sürüp '
                    'harita çıkarabilirsin (explorer yok)')
                return
            nav_cmd = ['ros2', 'launch', 'ctbot', 'navigation.launch.py',
                       'use_sim_time:=false']
            self.launch_name = 'Gerçek Keşif (SLAM + Nav2)'
        else:
            loc_cmd = [
                'ros2', 'launch', 'ctbot', 'localization.launch.py',
                'use_sim_time:=false', f'map:={mp}',
            ]
            self.procs['localization'] = Proc('localization', loc_cmd,
                                              ROOT, self.proc_q)
            self.append_log('[launch] ' + ' '.join(loc_cmd))
            nav_cmd = ['ros2', 'launch', 'ctbot', 'navigation.launch.py',
                       'use_sim_time:=false']
            self.launch_name = f'Gerçek Harita ({os.path.basename(mp)})'

        self.launch_proc = Proc('launch', nav_cmd, ROOT, self.proc_q)
        self.procs['launch'] = self.launch_proc
        self.lbl_stack.setText(f'Başlatılıyor: {self.launch_name}...')
        self.append_log('[launch] ' + ' '.join(nav_cmd))

    def start_lichtblick(self):
        """Lichtblick otomatik başlat (viz=lichtblick ise)."""
        if self.viz != 'lichtblick':
            return
        self.lb_start()

    def _host_cmd(self, script):
        host_exec = shutil.which('distrobox-host-exec')
        return [host_exec, script] if host_exec else [script]

    def lb_start(self):
        if self.lichtblick_started and self._port_listening(8765):
            self.append_log('[lichtblick] zaten aktif')
            return
        script = os.path.expanduser('~/.local/bin/lichtblick-up')
        if not os.path.isfile(script):
            self.append_log(f'[lichtblick] betik yok: {script}')
            return
        mode = '--sim' if self.sim else '--real'
        self.procs['lichtblick'] = Proc(
            'lichtblick', self._host_cmd(script) + [mode], ROOT, self.proc_q)
        self.lichtblick_started = True
        self._lb_status_t = 0.0
        self.append_log(
            f'[lichtblick] başlatılıyor ({mode}): http://127.0.0.1:8081 '
            '(ws://127.0.0.1:8765)')

    def lb_stop(self):
        script = os.path.expanduser('~/.local/bin/lichtblick-down')
        if not os.path.isfile(script):
            self.append_log(f'[lichtblick] betik yok: {script}')
            return
        self.procs['lichtblick_stop'] = Proc(
            'lichtblick-stop', self._host_cmd(script), ROOT, self.proc_q)
        self.lichtblick_started = False
        self._lb_status_t = 0.0
        self.append_log('[lichtblick] durduruluyor...')

    def lb_open_browser(self):
        url = 'http://127.0.0.1:8081'
        helium = os.path.expanduser('~/apps/Helium.AppImage')
        if not os.path.isfile(helium):
            self.append_log('[lichtblick] Helium bulunamadı')
            return
        host_exec = shutil.which('distrobox-host-exec')
        cmd = [host_exec, helium, url] if host_exec else [helium, url]
        self.procs['helium'] = Proc('helium', cmd, ROOT, self.proc_q)

    def _port_listening(self, port):
        """Bağlantı açmadan dinleyen soket var mı? (/proc/net/tcp*)."""
        want = f'{port:04X}'
        for path in ('/proc/net/tcp', '/proc/net/tcp6'):
            try:
                with open(path, encoding='ascii') as f:
                    for line in f.readlines()[1:]:
                        parts = line.split()
                        if len(parts) < 4:
                            continue
                        local, state = parts[1], parts[3]
                        if state == '0A' and local.rsplit(':', 1)[-1] == want:
                            return True
            except OSError:
                continue
        return False

    def update_lb_status(self):
        now = time.time()
        if now - self._lb_status_t < 2.0:
            return
        self._lb_status_t = now
        web = self._port_listening(8081)
        bridge = self._port_listening(8765)
        if web and bridge:
            text, color = 'Aktif: web 8081 · bridge 8765', '#4caf50'
        elif web:
            text, color = 'Web açık; bridge kapalı', '#e0b050'
        elif bridge:
            text, color = 'Bridge açık; web kapalı', '#e0b050'
        else:
            text, color = 'Kapalı', '#9aa0aa'
        self.lbl_lb.setText('Durum: ' + text)
        self.lbl_lb.setStyleSheet(f'color:{color};')

    def btick_start(self):
        if self.btick_started and self._port_listening(3000):
            self.append_log('[btick] zaten aktif')
            return
        script = os.path.expanduser('~/.local/bin/btick-up')
        if not os.path.isfile(script):
            self.append_log(f'[btick] betik yok: {script}')
            return
        self.procs['btick'] = Proc(
            'btick', self._host_cmd(script), ROOT, self.proc_q)
        self.btick_started = True
        self._btick_status_t = 0.0
        self.append_log(
            '[btick] başlatılıyor: http://127.0.0.1:3000 (Groot2 1667)')

    def btick_stop(self):
        script = os.path.expanduser('~/.local/bin/btick-down')
        if not os.path.isfile(script):
            self.append_log(f'[btick] betik yok: {script}')
            return
        self.procs['btick_stop'] = Proc(
            'btick-stop', self._host_cmd(script), ROOT, self.proc_q)
        self.btick_started = False
        self._btick_status_t = 0.0
        self.append_log('[btick] durduruluyor...')

    def btick_open_browser(self):
        url = 'http://127.0.0.1:3000'
        helium = os.path.expanduser('~/apps/Helium.AppImage')
        if not os.path.isfile(helium):
            self.append_log('[btick] Helium bulunamadı')
            return
        host_exec = shutil.which('distrobox-host-exec')
        cmd = [host_exec, helium, url] if host_exec else [helium, url]
        self.procs['helium_btick'] = Proc(
            'helium-btick', cmd, ROOT, self.proc_q)

    def update_btick_status(self):
        now = time.time()
        if now - self._btick_status_t < 2.0:
            return
        self._btick_status_t = now
        web = self._port_listening(3000)
        bt = self._port_listening(1667)
        if web and bt:
            text, color = 'Aktif: web 3000 · BT 1667', '#4caf50'
        elif web:
            text, color = 'Web açık; mission bekleniyor', '#e0b050'
        elif bt:
            text, color = 'BT yayını var; web kapalı', '#e0b050'
        else:
            text, color = 'Kapalı', '#9aa0aa'
        self.lbl_btick.setText('Durum: ' + text)
        self.lbl_btick.setStyleSheet(f'color:{color};')

    def stop_stack(self, clean=False):
        if not self.sim:
            self.stop_real_stack()
            return
        self.pending_explore = False
        self.stack_ready = False
        self.lichtblick_started = False
        self.btick_started = False
        self.stop_explore()
        p = self.procs.pop('launch', None)
        if p is None:
            p = self.launch_proc
        if p is not None:
            p.stop()
        self.launch_proc = None
        self.launch_name = ''
        self.lbl_stack.setText('Durduruldu')
        if clean:
            try:
                subprocess.run(['bash', 'tools/kill_sim.sh'], cwd=ROOT,
                               check=False, timeout=15)
            except Exception:
                pass
            self.append_log('[panel] kill_sim çalıştırıldı')

    def _kill_patterns(self, sig, patterns):
        for pat in patterns:
            try:
                subprocess.run(
                    ['pkill', f'-{sig}', '-f', pat],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    check=False)
            except Exception:
                pass

    def stop_real_stack(self):
        """Gerçek robot PC tarafı yığınını (SLAM/AMCL/Nav2/explorer) durdur.
        Pi'deki agent/LiDAR/TF süreçlerine dokunmaz."""
        if self.sim:
            return
        self.pending_explore = False
        self.stack_ready = False
        self.stack_kind = ''
        self._nav2_restarting = False
        self._nav2_apply_speed = False
        self.stop_explore()
        for name in ('slam', 'localization', 'nav2', 'localizer'):
            p = self.procs.pop(name, None)
            if p is not None:
                p.stop(wait=0.3)
        p = self.procs.pop('launch', None)
        if p is None:
            p = self.launch_proc
        if p is not None:
            p.stop(wait=0.3)
        self.launch_proc = None
        self.launch_name = ''
        self._kill_patterns('TERM', REAL_STACK_PATTERNS)
        self.lbl_stack.setText('Durduruldu')
        self.btn_nav2_restart.setEnabled(True)
        self.append_log('[stack] Gerçek yığın durduruldu')

    # ------------------------------------------------------------ Nav2 (gerçek)
    def _kill_nav2_processes(self, sig):
        """Dışarıdan/GUI'den başlatılmış Nav2 süreçlerini sonlandır."""
        p = self.procs.pop('nav2', None)
        if p is not None:
            p.stop(wait=0.3)
        lp = self.launch_proc
        if (not self.sim and lp is not None and lp.alive()):
            self.procs.pop('launch', None)
            lp.stop(wait=0.3)
            self.launch_proc = None
        self._kill_patterns(sig, NAV2_PROC_PATTERNS)

    def restart_nav2(self):
        """Gerçek robotta Nav2 + mission BT'yi durdurup yeniden başlat."""
        if self.sim:
            QMessageBox.information(
                self, 'Nav2',
                'Bu düğme gerçek robot (--real) içindir.\n'
                'Simülasyonda Ana → Başlat/Durdur kullanılır.')
            return
        if self._nav2_restarting:
            return
        ans = QMessageBox.question(
            self, 'Nav2 yeniden başlat',
            'Nav2 + mission BT durdurulup yeniden başlatılacak.\n'
            'Aktif hedef/rota iptal edilir. SLAM/LiDAR/agent çalışmaya '
            'devam eder.\n\nDevam edilsin mi?',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            return
        self._nav2_restarting = True
        self._nav2_apply_speed = False
        self.btn_nav2_restart.setEnabled(False)
        self.lbl_nav2.setText('Nav2: yeniden başlatılıyor...')
        try:
            self.node.cancel_all()
        except Exception:
            pass
        self.teleop_stop()
        self.append_log('[nav2] eski Nav2 süreçleri durduruluyor...')
        self._kill_nav2_processes('TERM')
        QTimer.singleShot(1500, self._start_nav2_after_stop)

    def _start_nav2_after_stop(self):
        if self.shutting_down:
            return
        self._kill_nav2_processes('KILL')
        cmd = ['ros2', 'launch', 'ctbot', 'navigation.launch.py',
               'use_sim_time:=false']
        p = Proc('launch', cmd, ROOT, self.proc_q)
        self.procs['launch'] = p
        self.launch_proc = p
        self.launch_name = 'Nav2 (gerçek)'
        self._stack_t = time.time()
        self.stack_ready = False
        self._nav2_restarting = False
        self._nav2_apply_speed = True
        self.btn_nav2_restart.setEnabled(True)
        self.append_log('[nav2] yeniden başlatıldı: ' + ' '.join(cmd))

    # ------------------------------------------------------------ keşif
    def explore_cmd(self):
        cmd = ['ros2', 'run', 'ctbot', 'frontier_explorer.py', '--ros-args']
        params = {
            'use_sim_time': 'true' if self.sim else 'false',
            'map_topic': '/map',
            'robot_base_frame': 'base_link',
            'min_frontier_size': self.sp_min_size.value(),
            'min_unknown_area': self.sp_unknown.value(),
            'min_useful_gain': self.sp_useful.value(),
            'min_gain_per_m': self.sp_gain_m.value(),
            'big_unknown_area': self.sp_big_unknown.value(),
            'approach_unreachable': 'true',
            'approach_max_gap': 2.0,
            'min_goal_distance': self.sp_min_goal.value(),
            'standoff_distance': self.sp_standoff.value(),
            'hard_give_up_after': float(self.sp_hard.value()),
            'return_home': 'true' if self.chk_return.isChecked() else 'false',
            'goal_timeout': 90.0,
            'give_up_after': 20.0,
            'relaxed_max_distance': 3.0,
            'planner_frequency': 0.5,
            'min_coverage_home': 0.6,
            'gain_weight': self.sp_gain.value(),
            'cost_weight': 2.0,
            'blacklist_ttl': 180.0,
            'stuck_timeout': 20.0,
            'stuck_move_threshold': 0.20,
        }
        for k, v in params.items():
            cmd += ['-p', f'{k}:={v}']
        return cmd

    def start_explore(self):
        if 'explore' in self.procs and self.procs['explore'].alive():
            return
        names = self.node.list_param_nodes()
        if any('frontier_explorer' in n for n in names):
            self.append_log('[panel] Dışarıdan explorer var; başlatılmadı')
            return
        if not any('slam_toolbox' in n for n in names):
            self.append_log('[panel] SLAM yok; keşif başlatılmadı')
            return
        self.procs['explore'] = Proc('explore', self.explore_cmd(), ROOT,
                                     self.proc_q)
        self.lbl_stack.setText('Keşif çalışıyor (panel)')
        self.append_log('[panel] Keşif başlatıldı')

    def stop_explore(self):
        p = self.procs.pop('explore', None)
        if p:
            p.stop()
        self.node.cancel_all()
        try:
            subprocess.run(['pkill', '-f', 'frontier_explorer.py'],
                           check=False)
        except Exception:
            pass
        self.append_log('[panel] Keşif durduruldu')

    def start_localizer(self):
        if 'localizer' in self.procs and self.procs['localizer'].alive():
            return
        cmd = ['ros2', 'run', 'ctbot', 'global_localizer.py', '--ros-args',
               '-p', f'use_sim_time:={"true" if self.sim else "false"}']
        self.procs['localizer'] = Proc('localizer', cmd, ROOT, self.proc_q)
        self.append_log('[panel] Global lokalizer başlatıldı')

    def stop_localizer(self):
        p = self.procs.pop('localizer', None)
        if p:
            p.stop()

    # ------------------------------------------------------------ harita
    def save_map(self):
        path, _ = QFileDialog.getSaveFileName(
            self, 'Haritayı kaydet', os.path.join(MAPS, 'ctbot_map'),
            'Harita (*.pgm *.yaml)')
        if not path:
            return
        for ext in ('.pgm', '.yaml'):
            if path.endswith(ext):
                path = path[:-len(ext)]
                break
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli',
               '-f', path, '--ros-args',
               '-p', f'use_sim_time:={"true" if self.sim else "false"}',
               '-p', 'save_map_timeout:=10.0']
        self.procs[f'map:{time.time():.0f}'] = Proc('map', cmd, ROOT,
                                                    self.proc_q)
        self.append_log(f'[panel] Harita kaydediliyor: {path}')

    def load_map(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'Harita yükle', MAPS, 'Harita (*.yaml)')
        if not path:
            return
        if self.node.load_map(path):
            self.append_log(f'[panel] Harita map_server\'a yüklendi: {path}')
        else:
            self.add_map_to_combo(path)
            _mi = self.cmb_mode.findData('amcl')
            if _mi >= 0:
                self.cmb_mode.setCurrentIndex(_mi)
            QMessageBox.information(
                self, 'Harita seçildi',
                'Çalışan map_server yok (Keşif/SLAM modunda normal).\n'
                'Harita seçildi; Harita (AMCL) modunda Başlat’a bas.')

    # ------------------------------------------------------------ parametre
    def refresh_param_nodes(self):
        # singleShot ile cagrilir; kapanis aninda calisirsa InvalidHandle
        # firlatip Qt'yi qFatal ile cokertiyordu -> guard sart.
        if self.shutting_down or not rclpy.ok():
            return
        try:
            current = self.param_nodes.currentText()
            names = self.node.list_param_nodes()
        except Exception:
            return
        self.param_nodes.clear()
        self.param_nodes.addItems(names)
        if current in names:
            self.param_nodes.setCurrentText(current)

    def refresh_params(self):
        if self.shutting_down or not rclpy.ok():
            return
        try:
            name = self.param_nodes.currentText()
        except Exception:
            return
        if not name:
            return
        client = self.node.param_client(name)
        fut = client.list_parameters(prefixes=[''], depth=0)
        fut.add_done_callback(lambda f, n=name: self._on_param_list(n, f))

    def _on_param_list(self, name, fut):
        try:
            names = list(fut.result().result.names)
        except Exception as e:
            self.append_log(f'[param] liste hatası: {e}')
            return
        if not names:
            return
        client = self.node.param_client(name)
        fut2 = client.get_parameters(names)
        fut2.add_done_callback(
            lambda f, n=name, ns=names: self._on_param_values(n, f, ns))

    def _on_param_values(self, name, fut, names):
        try:
            values = list(fut.result().values)
        except Exception as e:
            self.append_log(f'[param] değer hatası: {e}')
            return
        self.param_table.setRowCount(0)
        self.param_table.setUpdatesEnabled(False)
        for i, pv in enumerate(values):
            r = self.param_table.rowCount()
            self.param_table.insertRow(r)
            pname = names[i] if i < len(names) else ''
            typ, text = self.pv_to_text(pv)
            self.param_table.setItem(r, 0, QTableWidgetItem(pname))
            self.param_table.setItem(r, 1, QTableWidgetItem(typ))
            it = QTableWidgetItem(text)
            it.setData(Qt.UserRole, pv.type)
            self.param_table.setItem(r, 2, it)
        self.param_table.setUpdatesEnabled(True)
        self.filter_params(self.param_filter.text())
        self.append_log(f'[param] {name}: {len(values)} parametre')

    def pv_to_text(self, pv):
        from rcl_interfaces.msg import ParameterType as PT
        t = pv.type
        if t == PT.PARAMETER_BOOL:
            return 'bool', str(pv.bool_value)
        if t == PT.PARAMETER_INTEGER:
            return 'int', str(pv.integer_value)
        if t == PT.PARAMETER_DOUBLE:
            return 'double', str(pv.double_value)
        if t == PT.PARAMETER_STRING:
            return 'string', pv.string_value
        if t == PT.PARAMETER_BOOL_ARRAY:
            return 'bool[]', str(list(pv.bool_array_value))
        if t == PT.PARAMETER_INTEGER_ARRAY:
            return 'int[]', str(list(pv.integer_array_value))
        if t == PT.PARAMETER_DOUBLE_ARRAY:
            return 'double[]', str(list(pv.double_array_value))
        if t == PT.PARAMETER_STRING_ARRAY:
            return 'string[]', str(list(pv.string_array_value))
        if t == PT.PARAMETER_BYTE_ARRAY:
            return 'byte[]', str(list(pv.byte_array_value))
        return str(t), ''

    def filter_params(self, text):
        text = (text or '').lower()
        for r in range(self.param_table.rowCount()):
            item = self.param_table.item(r, 0)
            hidden = bool(text) and text not in (item.text().lower() if item else '')
            self.param_table.setRowHidden(r, hidden)

    def _set_param(self, name, ptype, text):
        from rcl_interfaces.msg import ParameterType as PT
        try:
            if ptype == PT.PARAMETER_BOOL:
                val = text.strip().lower() in ('1', 'true', 'yes', 'on')
            elif ptype == PT.PARAMETER_INTEGER:
                val = int(text)
            elif ptype == PT.PARAMETER_DOUBLE:
                val = float(text)
            else:
                val = text
        except Exception as e:
            self.append_log(f'[param] {name}: değer hatası ({e})')
            return
        client = self.node.param_client(self.param_nodes.currentText())
        fut = client.set_parameters([Parameter(name, value=val)])
        fut.add_done_callback(
            lambda f, n=name: self.append_log(
                f'[param] {n} = {text} → {f.result().results[0].successful}'))

    def apply_param_selected(self):
        r = self.param_table.currentRow()
        if r < 0:
            return
        name = self.param_table.item(r, 0).text()
        it = self.param_table.item(r, 2)
        self._set_param(name, it.data(Qt.UserRole), it.text())

    def apply_params_changed(self):
        for r in range(self.param_table.rowCount()):
            if self.param_table.isRowHidden(r):
                continue
            name = self.param_table.item(r, 0).text()
            it = self.param_table.item(r, 2)
            self._set_param(name, it.data(Qt.UserRole), it.text())

    # ------------------------------------------------------------ dosya
    def cfg_path(self):
        return self.cfg_combo.currentData()

    def load_cfg(self):
        path = self.cfg_path()
        try:
            with open(path, encoding='utf-8') as f:
                self.cfg_edit.setPlainText(f.read())
            self.append_log(f'[dosya] yüklendi: {os.path.relpath(path, ROOT)}')
        except Exception as e:
            self.append_log(f'[dosya] hata: {e}')

    def save_cfg(self):
        path = self.cfg_path()
        text = self.cfg_edit.toPlainText()
        if path.endswith('.yaml'):
            try:
                yaml.safe_load(text)
            except Exception as e:
                QMessageBox.critical(self, 'YAML hatası', str(e))
                return
        elif path.endswith('.py'):
            try:
                compile(text, path, 'exec')
            except Exception as e:
                QMessageBox.critical(self, 'Python hatası', str(e))
                return
        try:
            if os.path.exists(path):
                shutil.copy2(path, path + '.bak')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(text)
            self.append_log(f'[dosya] kaydedildi: {os.path.relpath(path, ROOT)} '
                            '(yeniden başlatınca geçerli)')
        except Exception as e:
            self.append_log(f'[dosya] yazma hatası: {e}')

    def save_log(self):
        path, _ = QFileDialog.getSaveFileName(
            self, 'Logu kaydet', os.path.expanduser('~/ctbot_gui.log'),
            'Log (*.log *.txt)')
        if path:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(self.log_edit.toPlainText())

    # ------------------------------------------------------------ teleop
    def teleop_set(self, key, on):
        self.teleop[key] = on
        self.teleop_zero_sent = False

    def teleop_stop(self):
        self.teleop = {k: False for k in self.teleop}
        self.node.cmd_pub.publish(Twist())
        self.teleop_zero_sent = True
        if self.gamepad_enabled:
            self.gamepad_enabled = False
            try:
                self.btn_gp.setText('Başlat')
                self.lbl_gp.setText(
                    f'Gamepad: {self.gp_name or "-"} durduruldu')
            except Exception:
                pass

    def teleop_publish(self):
        if self.gamepad_enabled and self.tabs.currentWidget() is self.teleop_tab:
            lin, ang, stop = self.gamepad_read()
            if stop:
                self.teleop_stop()
                return
            if not lin and not ang:
                if not self.teleop_zero_sent:
                    self.node.cmd_pub.publish(Twist())
                    self.teleop_zero_sent = True
                return
            t = Twist()
            t.linear.x = lin
            t.angular.z = ang
            self.node.cmd_pub.publish(t)
            self.teleop_zero_sent = False
            return
        lin = (1 if self.teleop['f'] else 0) - (1 if self.teleop['b'] else 0)
        ang = (1 if self.teleop['l'] else 0) - (1 if self.teleop['r'] else 0)
        if not lin and not ang:
            if not self.teleop_zero_sent:
                self.node.cmd_pub.publish(Twist())
                self.teleop_zero_sent = True
            return
        t = Twist()
        t.linear.x = lin * self.sp_lin.value()
        t.angular.z = ang * self.sp_ang.value()
        self.node.cmd_pub.publish(t)
        self.teleop_zero_sent = False

    def keyPressEvent(self, ev):
        if self.tabs.currentWidget() is not self.teleop_tab:
            return super().keyPressEvent(ev)
        fw = QApplication.focusWidget()
        if fw not in (None, self, self.btn_f, self.btn_b, self.btn_l,
                      self.btn_r, self.btn_stop):
            return super().keyPressEvent(ev)
        k = ev.key()
        if k in (Qt.Key_W, Qt.Key_Up):
            self.teleop['f'] = True
        elif k in (Qt.Key_S, Qt.Key_Down):
            self.teleop['b'] = True
        elif k in (Qt.Key_A, Qt.Key_Left):
            self.teleop['l'] = True
        elif k in (Qt.Key_D, Qt.Key_Right):
            self.teleop['r'] = True
        elif k == Qt.Key_Space:
            self.teleop_stop()
        else:
            return super().keyPressEvent(ev)

    def keyReleaseEvent(self, ev):
        k = ev.key()
        if k in (Qt.Key_W, Qt.Key_Up):
            self.teleop['f'] = False
        elif k in (Qt.Key_S, Qt.Key_Down):
            self.teleop['b'] = False
        elif k in (Qt.Key_A, Qt.Key_Left):
            self.teleop['l'] = False
        elif k in (Qt.Key_D, Qt.Key_Right):
            self.teleop['r'] = False
        else:
            return super().keyReleaseEvent(ev)

    # ------------------------------------------------------------ kapanış
    def closeEvent(self, ev):
        self.shutting_down = True
        self.timer.stop()
        self.teleop_timer.stop()
        self.stop_stack(clean=False)
        for p in list(self.procs.values()):
            p.stop(wait=1.0)
        try:
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
        ev.accept()


# ============================================================ main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--real', action='store_true',
                    help='gerçek robot (use_sim_time=false)')
    ap.add_argument('--viz', choices=['lichtblick', 'rviz'],
                    default='rviz',
                    help='Görselleştirme: rviz (varsayılan) veya lichtblick')
    ap.add_argument('--rviz', dest='viz', action='store_const', const='rviz',
                    help='RViz ile aç (varsayılan)')
    ap.add_argument('--lb', '--lichtblick', dest='viz', action='store_const',
                    const='lichtblick',
                    help='Lichtblick ile aç (isteğe bağlı)')
    ap.set_defaults(viz='rviz')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args()

    rclpy.init(args=[])
    node = Bridge(use_sim=not args.real)

    if args.selftest:
        t0 = time.time()
        while time.time() - t0 < 8.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.update_rates()
        node.update_tf()
        print(f'SELFTEST map={node.map_msg is not None} '
              f'scan_hz={node.scan_hz:.1f} tf={node.robot is not None} '
              f'clock={node.clock_seen}')
        node.destroy_node()
        rclpy.shutdown()
        return

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    app = QApplication([])
    app.setApplicationName('CTBOT Kontrol')
    app.setStyle('Fusion')
    app.setStyleSheet(STYLE)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    win = MainWindow(node, sim=not args.real, viz=args.viz)
    win.show()
    try:
        app.exec_()
    finally:
        try:
            win.shutting_down = True
            win.timer.stop()
            win.teleop_timer.stop()
        except Exception:
            pass
        if rclpy.ok():
            try:
                node.destroy_node()
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
