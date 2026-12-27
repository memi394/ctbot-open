#!/usr/bin/env bash
# NavigateToPose hedefi gönder (map frame).
#   ./tools/goal.sh X Y [yaw_rad]
# Örnek: ./tools/goal.sh -1.0 0.0        (robotun 1 m arkasına)
#        ./tools/goal.sh 2.0 1.5 1.57

set -u
X=${1:?kullanim: goal.sh X Y [yaw]}
Y=${2:?kullanim: goal.sh X Y [yaw]}
YAW=${3:-0.0}

QZ=$(python3 -c "import math; print(math.sin($YAW/2))")
QW=$(python3 -c "import math; print(math.cos($YAW/2))")

echo "Hedef: x=$X y=$Y yaw=$YAW"
timeout 40 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: $QZ, w: $QW}}}}" \
--feedback 2>&1 | grep -E "Goal accepted|distance_remaining|finished with status" | head -20
