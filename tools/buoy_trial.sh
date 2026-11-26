#!/bin/bash
# buoy_trial.sh LABEL ADAPTIVE(true|false) — 출발선에서 게이트 6쌍을 시험용 추종기로 지나간다
LABEL=$1; ADAPT=$2
S=/mnt/c/Users/kyumi/OneDrive/문서/MATLAB/2026캡스톤2/TermProject/TP_test
source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash
source ~/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=11 GZ_PARTITION=hy1

# 1) 이전 KABOAT 스택 · 추종기 정리 (패턴은 실행 경로로 시작 — 자기 셸과 안 겹침)
pkill -INT -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch kaboat_vrx_bridge'
sleep 4
pkill -f '^/usr/bin/python3 /home/yumin/capstone_ws/install/(kaboat_vrx_bridge|buoy_avoidance_pkg|auto_usv_pkg)/lib/'
pkill -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 (run kaboat_vrx_bridge|topic pub -r 2 /usv/state/goal_enu)'
sleep 2
echo "[$LABEL] 남은 노드: $(pgrep -fc '^/usr/bin/python3 /home/yumin/capstone_ws/install/')"

# 2) 스택 (부표 모드 5)
PYTHONNOUSERSITE=1 nohup ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py mode:=5 adaptive_roi:=$ADAPT \
  > /tmp/kaboat_$LABEL.log 2>&1 &
sleep 12

# 3) 출발선으로, 가라앉히기
for s in left right bow; do timeout 3 ros2 topic pub --once /wamv/thrusters/$s/thrust std_msgs/msg/Float64 "{data: 0.0}" >/dev/null 2>&1; done
cd ~/capstone_ws/src/term_project/TP_haeyang && bash goto.sh start > /dev/null 2>&1
sleep 4
echo "[$LABEL] 출발 $(date +%T)"

# 4) 기록 + 목표 + 추종기
PYTHONNOUSERSITE=1 python3 $S/rec_track.py /tmp/track_$LABEL.csv > /dev/null 2>&1 &
REC=$!
ros2 topic pub -r 2 /usv/state/goal_enu geometry_msgs/msg/Point "{x: 0.0, y: 10.0, z: 0.0}" > /dev/null 2>&1 &
GP=$!
PYTHONNOUSERSITE=1 ros2 run kaboat_vrx_bridge vfh_test_follower --ros-args -r /vfh/command:=/kaboat/vfh/command > /tmp/follower_$LABEL.log 2>&1 &
FO=$!

# 5) 북 6 m 넘거나 200 s
for i in $(seq 1 100); do
  sleep 2
  n=$(tail -1 /tmp/track_$LABEL.csv 2>/dev/null | cut -d, -f3)
  python3 -c "import sys; sys.exit(0 if float('${n:-0}' or 0) >= 6 else 1)" 2>/dev/null && break
done
echo "[$LABEL] 끝 $(date +%T)  N=$n"

# 6) 멈춤
kill $FO $GP 2>/dev/null
pkill -f '^/usr/bin/python3 /home/yumin/capstone_ws/install/kaboat_vrx_bridge/lib/kaboat_vrx_bridge/vfh_test_follower'
sleep 1
for s in left right bow; do timeout 3 ros2 topic pub --once /wamv/thrusters/$s/thrust std_msgs/msg/Float64 "{data: 0.0}" >/dev/null 2>&1; done
kill $REC 2>/dev/null
cp /tmp/track_$LABEL.csv /tmp/kaboat_$LABEL.log $S/
