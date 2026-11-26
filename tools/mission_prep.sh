#!/bin/bash
# mission_prep.sh LABEL COLOR [동 북 yaw] — 전 구간 VRX 시험 준비 (2026-11-26, loiter_prep.sh 에서)
#   KABOAT 스택을 search_color:=COLOR, mode:=-1 로 다시 띄우고, 배를 출발점(동 0, 북 -32, 북향)에 두고, 항적 기록을 켠다
#   끝난 뒤: loiter_stop.sh LABEL
LABEL=$1; COLOR=${2:-red}; E=${3:-0}; N=${4:--32}; YAW=${5:-90}
S=/mnt/c/Users/kyumi/OneDrive/문서/MATLAB/2026캡스톤2/TermProject
source /opt/ros/humble/setup.bash; source ~/vrx_ws/install/setup.bash; source ~/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=11 GZ_PARTITION=hy1
zero_gz() { for k in $(seq 1 6); do for s in left right bow; do timeout 2 gz topic -t /wamv/thrusters/$s/thrust -m gz.msgs.Double -p 'data: 0'; done; sleep 0.2; done; }
pkill -INT -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch kaboat_vrx_bridge'
sleep 4
pkill -f '^/usr/bin/python3 /home/yumin/capstone_ws/install/(kaboat_vrx_bridge|buoy_avoidance_pkg|auto_usv_pkg|rolling_window_planner_pkg)/lib/'
pkill -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 (run kaboat_vrx_bridge|topic pub -r 2 /usv/)'
pkill -f 'TP_test/rec_track\.py'
sleep 2
echo "[$LABEL] 남은 노드: $(pgrep -fc '^/usr/bin/python3 /home/yumin/capstone_ws/install/')"
PYTHONNOUSERSITE=1 nohup ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py mode:=-1 search_color:=$COLOR > /tmp/kaboat_$LABEL.log 2>&1 &
sleep 12
zero_gz
(cd ~/capstone_ws/src/term_project/TP_haeyang && bash goto.sh -- $E $N $YAW > /dev/null 2>&1)
sleep 4
PYTHONNOUSERSITE=1 nohup python3 $S/TP_test/rec_track.py /tmp/track_$LABEL.csv > /dev/null 2>&1 &
sleep 3
echo "[$LABEL] 준비 끝 $(date +%T): 색 $COLOR, 배 (동 $E, 북 $N, yaw $YAW), 기록 $(wc -l < /tmp/track_$LABEL.csv) 줄"
