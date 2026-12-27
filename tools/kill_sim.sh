#!/usr/bin/env bash
# CTBOT simülasyon + navigasyon süreçlerini temiz kapatır.
# Kullanım:  ./tools/kill_sim.sh   (veya: bash tools/kill_sim.sh)
#
# Neden gerekli: launch'lar C4/Ctrl+Z ile kapatılırsa bazı node'lar
# (özellikle ros_gz_bridge, nav2_*) arkada kalır. Artık süreçler bir sonraki
# oturumda eski verilerle karışıp "hareket yok / TF yok" belirtisi verir.

set -u

echo "CTBOT süreçleri kapatılıyor..."
patterns=(
  "ros2 launch ctbot"
  "gz sim"
  "parameter_bridge"
  "slam_toolbox"
  "nav2_controller"
  "nav2_planner"
  "nav2_behaviors"
  "nav2_bt_navigator"
  "nav2_waypoint_follower"
  "nav2_lifecycle_manager"
  "nav2_costmap_2d"
  "nav2_map_server"
  "nav2_amcl"
  "frontier_explorer"
  "explore_lite"
  "safety_watchdog"
  "odom_tf_broadcaster"
  "global_localizer"
  "robot_state_publisher"
  "rviz2"
  "ros2 run ros_gz_bridge"
)

for p in "${patterns[@]}"; do
  while read -r pid; do
    [ -z "$pid" ] && continue
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)
    case "$cmd" in
      *kill_sim*|*pgrep*|*"bash -c"*|*"sh -c"*) continue ;;
    esac
    kill -9 "$pid" 2>/dev/null || true
  done < <(pgrep -f "$p" 2>/dev/null || true)
done

sleep 2

left=$(pgrep -fa "gz sim|parameter_bridge|nav2_|slam_toolbox|frontier_explorer|safety_watchdog" 2>/dev/null | grep -v pgrep || true)
if [ -n "$left" ]; then
  echo "UYARI: hâlâ kalan süreçler:"
  echo "$left"
else
  echo "Temiz. Yeni oturum başlatabilirsin:"
  echo "  source install/setup.zsh"
  echo "  ros2 launch ctbot explore_bringup.launch.py [controller:=rpp|graceful]"
fi
