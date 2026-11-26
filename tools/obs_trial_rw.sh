#!/bin/bash
# obs_trial_rw.sh LABEL [초] — WP2(-20,-14)에서 종료 게이트 너머(-76,-39)까지, rolling window 계획기(ca:=rw) + 시험용 추종기 (2026-11-26)
LABEL=$1; TMAX=${2:-360}
S=/mnt/c/Users/kyumi/OneDrive/문서/MATLAB/2026캡스톤2/TermProject/TP_test
source /opt/ros/humble/setup.bash
source ~/vrx_ws/install/setup.bash
source ~/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=11 GZ_PARTITION=hy1
zero_gz() { for k in $(seq 1 10); do for s in left right bow; do gz topic -t /wamv/thrusters/$s/thrust -m gz.msgs.Double -p 'data: 0'; done; sleep 0.2; done; }

# 1) 이전 스택 · 추종기 정리 (패턴은 실행 경로로 시작)
pkill -INT -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch kaboat_vrx_bridge'
sleep 4
pkill -f '^/usr/bin/python3 /home/yumin/capstone_ws/install/(kaboat_vrx_bridge|buoy_avoidance_pkg|auto_usv_pkg|rolling_window_planner_pkg)/lib/'
pkill -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 (run kaboat_vrx_bridge|topic pub -r 2 /usv/(state/goal_enu|cmd/operation_mode))'
sleep 2
echo "[$LABEL] 남은 노드: $(pgrep -fc '^/usr/bin/python3 /home/yumin/capstone_ws/install/')"

# 2) 스택 (충돌회피 모드 3)
PYTHONNOUSERSITE=1 nohup ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py mode:=-1 ca:=rw > /tmp/kaboat_$LABEL.log 2>&1 &
sleep 12

# 3) WP2 로, 가라앉히기
zero_gz
cd ~/capstone_ws/src/term_project/TP_haeyang && bash goto.sh wp2 > /dev/null 2>&1
sleep 4
echo "[$LABEL] 출발 $(date +%T)"

# 4) 기록 + 목표 + 추종기
PYTHONNOUSERSITE=1 python3 $S/rec_track.py /tmp/track_$LABEL.csv > /dev/null 2>&1 &
REC=$!
PYTHONNOUSERSITE=1 python3 $S/rec_rw.py /tmp/rw_$LABEL > /tmp/recrw_$LABEL.log 2>&1 &
REC2=$!
# 기록이 실제로 쌓이기 시작한 뒤 출발 (O1 은 처음 42 s 가 빠졌음)
for k in $(seq 1 60); do
  [ "$(wc -l < /tmp/rw_${LABEL}_ctl.csv 2>/dev/null || echo 0)" -gt 5 ] && [ "$(wc -l < /tmp/track_$LABEL.csv 2>/dev/null || echo 0)" -gt 5 ] && break
  sleep 1
done
if [ "$(wc -l < /tmp/rw_${LABEL}_ctl.csv 2>/dev/null || echo 0)" -le 5 ]; then
  echo "[$LABEL] 기록기가 60 s 안에 시작하지 않음 — 출발하지 않고 중단 (/tmp/recrw_$LABEL.log 확인)"
  kill $REC $REC2 2>/dev/null; exit 1
fi
echo "[$LABEL] 기록 시작 확인 $(date +%T)"
ros2 topic pub -r 2 /usv/state/goal_enu geometry_msgs/msg/Point "{x: -76.0, y: -39.0, z: 0.0}" > /dev/null 2>&1 &
GP=$!
# Simulink 처럼 출발 순간에 mode 3 (launch 는 mode:=-1 이라 그 전엔 모드 없음)
ros2 topic pub -r 2 /usv/cmd/operation_mode std_msgs/msg/Int32 "{data: 3}" > /dev/null 2>&1 &
MP=$!
PYTHONNOUSERSITE=1 ros2 run kaboat_vrx_bridge vfh_test_follower --ros-args -r /vfh/command:=/kaboat/vfh/command > /tmp/follower_$LABEL.log 2>&1 &
FO=$!

# 5) 동 -74 보다 서쪽이거나, TMAX 초, 또는 60 s 동안 3 m 도 못 움직이면 끝
last_e=""; last_n=""; still=0
for i in $(seq 1 $((TMAX / 2))); do
  sleep 2
  row=$(tail -1 /tmp/track_$LABEL.csv 2>/dev/null)
  e=$(echo "$row" | cut -d, -f2); n=$(echo "$row" | cut -d, -f3)
  python3 -c "import sys; sys.exit(0 if float('${e:-0}' or 0) <= -74 else 1)" 2>/dev/null && { echo "[$LABEL] 도착"; break; }
  if [ $((i % 30)) -eq 0 ]; then
    if [ -n "$last_e" ] && python3 -c "import math,sys; sys.exit(0 if math.hypot($e-($last_e),$n-($last_n))<3 else 1)"; then
      echo "[$LABEL] 60 s 동안 3 m 미만 이동 — 갇힘으로 보고 중단 (동 $e 북 $n)"; break
    fi
    last_e=$e; last_n=$n
  fi
done
echo "[$LABEL] 끝 $(date +%T)  동=$e 북=$n"

# 6) 멈춤 (추력 0 은 gz 로 직접)
kill $FO $GP $MP 2>/dev/null
pkill -f '^/usr/bin/python3 /home/yumin/capstone_ws/install/kaboat_vrx_bridge/lib/kaboat_vrx_bridge/vfh_test_follower'
zero_gz
kill $REC 2>/dev/null
kill -INT $REC2 2>/dev/null; sleep 3
cp /tmp/track_$LABEL.csv /tmp/kaboat_$LABEL.log /tmp/rw_${LABEL}_ctl.csv /tmp/rw_${LABEL}_path.csv /tmp/rw_${LABEL}_grid.npz /tmp/rw_${LABEL}_segs.csv /tmp/rw_${LABEL}_segs_hist.csv $S/
