#!/bin/bash
# mission_stop.sh LABEL — Simulink 시험 뒤 추력 0 (gz 직접, 추진기는 마지막 명령을 유지함) + 기록 정리
LABEL=$1
S=/mnt/c/Users/kyumi/OneDrive/문서/MATLAB/2026캡스톤2/TermProject/TP_mission
source /opt/ros/humble/setup.bash; export GZ_PARTITION=hy1
for k in $(seq 1 8); do for s in left right bow; do timeout 2 gz topic -t /wamv/thrusters/$s/thrust -m gz.msgs.Double -p 'data: 0'; done; sleep 0.2; done
pkill -f 'TP_test/rec_track\.py'; sleep 1
cp /tmp/track_$LABEL.csv /tmp/kaboat_$LABEL.log $S/
grep -a -E "vrx_search_target]|docking|rw_front" $S/kaboat_$LABEL.log | sed -E 's/\x1b\[[0-9;]*m//g' | cut -c1-150 | tail -15
echo "[$LABEL] 정리 끝"
