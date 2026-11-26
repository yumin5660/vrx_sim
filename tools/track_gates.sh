#!/bin/bash
# 배 북쪽 위치와 부표 노드의 passed 수를 8 s 마다 찍는다. N >= $1 이거나 $2 회면 끝.
source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash
source ~/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=11
STOP_N=${1:-6}; MAXI=${2:-20}
for i in $(seq 1 "$MAXI"); do
  y=$(timeout 6 ros2 topic echo --once --field pose.pose.position.y /wamv/sensors/position/ground_truth_odometry 2>/dev/null | head -1)
  p=$(grep -o "passed=[0-9]*" /tmp/kaboat_launch.log | tail -1)
  t=$(grep -o "tracks R[0-9]*/G[0-9]*" /tmp/kaboat_launch.log | tail -1)
  echo "$(date +%T) N=${y:0:6} $p $t"
  python3 -c "import sys; sys.exit(0 if float('${y:-0}' or 0) >= $STOP_N else 1)" && break
  sleep 8
done
