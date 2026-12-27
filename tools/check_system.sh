#!/usr/bin/env bash
# CTBOT sistem sağlık kontrolü — launch çalışırken, container içinde çalıştır.
#   ./tools/check_system.sh
# Çıktıyı olduğu gibi paylaşabilirsin.

set -u
echo "=== CTBOT SAĞLIK KONTROLÜ ==="
date

echo
echo "--- 1) Node'lar ---"
ros2 node list 2>/dev/null | sort | sed 's/^/  /'
n=$(ros2 node list 2>/dev/null | wc -l)
echo "  (toplam: $n)"

echo
echo "--- 2) Lifecycle ---"
for node in /bt_navigator /controller_server /planner_server; do
  printf "  %-20s " "$node"
  timeout 4 ros2 lifecycle get "$node" 2>&1 | head -1
done

echo
echo "--- 3) Sensör/veri akışı (2 sn) ---"
for t in /scan /odom /tf /map; do
  printf "  %-8s " "$t"
  timeout 5 ros2 topic hz "$t" 2>&1 | grep -m1 "average rate" || echo "VERİ YOK"
done

echo
echo "--- 4) Action sunucusu ---"
ros2 action info /navigate_to_pose 2>&1 | sed 's/^/  /' | head -6

echo
echo "--- 5) TF zinciri (map->base_link) ---"
timeout 6 ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true 2>&1 \
  | grep -m1 -A2 "Translation" | sed 's/^/  /'

echo
echo "--- 6) Güvenlik ---"
timeout 4 ros2 topic echo /safety/status --once 2>&1 | head -2 | sed 's/^/  /'

echo
echo "--- 7) Keşif ---"
timeout 4 ros2 topic echo /explore/status --once 2>&1 | head -2 | sed 's/^/  /'

echo
echo "=== BİTTİ ==="
