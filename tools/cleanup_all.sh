#!/bin/bash
# 이 세션에서 띄운 것 전부 정리 — 패턴은 실행 경로로 시작하게 고정 (자기 셸과 안 겹치게)
source /opt/ros/humble/setup.bash
export GZ_PARTITION=hy1
# 추력 0 (gz 직접)
for k in 1 2 3; do for s in left right bow; do timeout 2 gz topic -t /wamv/thrusters/$s/thrust -m gz.msgs.Double -p 'data: 0' 2>/dev/null; done; done
# KABOAT 스택 · 추종기 · 목표 발행 · 프로브
pkill -INT -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch kaboat_vrx_bridge'
sleep 3
pkill -f '^/usr/bin/python3 /home/yumin/capstone_ws/install/(kaboat_vrx_bridge|buoy_avoidance_pkg|auto_usv_pkg|rolling_window_planner_pkg)/lib/'
pkill -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 (run kaboat_vrx_bridge|topic pub)'
pkill -f '^python3 (roi_probe|rec_track)\.py'
pkill -f '^python3 /mnt/c/Users/kyumi/AppData/Local/Temp/claude/.*/(roi_probe|rec_track)\.py'
# RViz
pkill -f '^/opt/ros/humble/lib/rviz2/rviz2'
# 가제보 · 브리지 (과목 정리 스크립트)
bash ~/capstone_ws/src/term_project/TP_vrx_lite/stop_vrx.sh > /tmp/stop_vrx.log 2>&1
pkill -f '^/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge'
sleep 3
echo "== 남은 것"
ps -eo pid,lstart,args | grep -E 'gz sim|parameter_bridge|rviz2|ros2 launch|ros2 run|ros2 topic pub|capstone_ws/install|robot_state_publisher|roi_probe|rec_track|monitor_sim' | grep -v grep | cut -c1-150
echo "(위가 비어 있으면 정리 완료)"
