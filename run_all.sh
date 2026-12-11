#!/usr/bin/env bash
# run_all.sh — KABOAT 종합임무 ROS 2 쪽 전부를 한 번에 띄운다 (요구조건 E2: 쉘 스크립트 하나 + Simulink)
#
#   bash run_all.sh            # 도킹 표식 r (빨강 세모)
#   bash run_all.sh g          # g 초록 원 · b 파랑 네모
#   BUILD=1 bash run_all.sh    # 패키지를 다시 빌드한 뒤 띄움
#
#   하는 일
#     0) 남은 가제보 · 노드 정리
#     1) 의존성 확인 (scikit-learn → <작업공간>/pylib, 없으면 설치) · 처음이면 colcon 빌드
#     2) 배 URDF 만들기 — 교수님 make_wamv_term.sh 로 만들고 카메라만 1024×576 · HFOV 110° 로 바꾼 사본
#        (교수님 파일은 고치지 않음. 인지 보정값 calib_vrx.yaml 이 이 카메라 기준)
#     3) 가제보 + 해양누리 월드 (배는 출발선 동 0 · 북 −32 · 북향) → ground truth 가 나올 때까지 기다림
#     4) 인지·국소계획 스택 (vrx_kaboat.launch.py, mode -1 = Simulink 가 모드를 낼 때까지 대기)
#     5) 배 풀기
#   그다음 Windows MATLAB 에서 matlab_scripts_and_model/term_project_script_1.m 실행 → Simulink Run
#   끝낼 때는 이 터미널에서 Ctrl+C — 추력 0 · 스택 · 가제보를 전부 내림
#
#   환경변수 (없으면 기본값)
#     ROS_DOMAIN_ID=11  (term_project_script_1.m 의 ros_domain_id 와 같아야 함)
#     GZ_PARTITION=hy1
#     TP_HAEYANG=<해양누리 월드 폴더>  (안 주면 아래 후보에서 찾음)

# (set -u 는 쓰지 않음 — ROS setup.bash 가 정의 안 된 변수를 읽음)
DOCK="${1:-r}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"     # <작업공간>/src/vrx_full_mission
WS="$(cd "$HERE/../.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-11}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
export KABOAT_PYLIB="$WS/pylib"
LOG="$WS/log_run/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG"
say() { printf '\n[run_all] %s\n' "$*"; }
die() { printf '\n[run_all] 실패: %s\n' "$*" >&2; exit 1; }

case "$DOCK" in r|g|b) ;; *) die "도킹 표식은 r · g · b 중 하나 (받은 값: $DOCK)";; esac

#  해양누리 월드 폴더
TPH=""
for c in "${TP_HAEYANG:-}" \
         "$HOME/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang" \
         "$WS/src/term_project/TP_haeyang" \
         "$WS/src/60-텀프로젝트/TP_haeyang"; do
  if [ -n "$c" ] && [ -f "$c/haeyang.launch.py" ] && [ -f "$c/haeyangnuri.sdf" ]; then TPH="$c"; break; fi
done
[ -n "$TPH" ] || die "해양누리 월드 폴더(TP_haeyang)를 못 찾음 — TP_HAEYANG=<경로> bash run_all.sh"
LITE="$(cd "$TPH/../TP_vrx_lite" && pwd)" || die "TP_vrx_lite 폴더가 없음 ($TPH/../TP_vrx_lite)"

source /opt/ros/humble/setup.bash
[ -f "$HOME/vrx_ws/install/setup.bash" ] && source "$HOME/vrx_ws/install/setup.bash"

stop_all() {
  pkill -INT -f 'ros2 launch kaboat_vrx_bridge' 2>/dev/null; sleep 3
  pkill -f "$WS/install/.*/lib/" 2>/dev/null
  pkill -f 'tf2_ros/static_transform_publisher' 2>/dev/null
  pkill -INT -f 'haeyang.launch.py' 2>/dev/null; sleep 2
  [ -f "$LITE/stop_vrx.sh" ] && bash "$LITE/stop_vrx.sh" > /dev/null 2>&1
  pkill -f 'ros_gz_bridge/parameter_bridge' 2>/dev/null
  pkill -f 'gz sim' 2>/dev/null
  fastdds shm clean > /dev/null 2>&1
}
zero_thrust() {
  for k in 1 2 3; do for s in left right bow; do
    timeout 2 gz topic -t /wamv/thrusters/$s/thrust -m gz.msgs.Double -p 'data: 0' > /dev/null 2>&1
  done; done
}

#  0) 정리
say "0/5 남은 가제보 · 노드 정리"
stop_all

#  1) 의존성 · 빌드
say "1/5 의존성 · 빌드 확인"
if ! PYTHONNOUSERSITE=1 PYTHONPATH="$KABOAT_PYLIB" python3 -c "import sklearn" 2>/dev/null; then
  echo "  scikit-learn 이 없음 → $KABOAT_PYLIB 에 설치 (도킹 검출 노드용, sudo 불필요)"
  pip3 install --target "$KABOAT_PYLIB" scikit-learn==1.1.3 > "$LOG/pip.log" 2>&1 || die "scikit-learn 설치 실패 ($LOG/pip.log)"
fi
PKGS="px4_msgs kaboat_vrx_bridge buoy_avoidance_pkg auto_usv_pkg rolling_window_planner_pkg ugv_docking_pkg"
if [ "${BUILD:-0}" = 1 ] || [ ! -f "$WS/install/kaboat_vrx_bridge/share/kaboat_vrx_bridge/package.xml" ]; then
  echo "  colcon 빌드 (처음 한 번, 수 분)"
  (cd "$WS" && colcon build --packages-select $PKGS > "$LOG/build.log" 2>&1) || die "빌드 실패 ($LOG/build.log)"
fi
source "$WS/install/setup.bash"

#  2) 배 URDF — 카메라 110° 사본
U="$WS/wamv/wamv_kaboat_lite.urdf"
if [ ! -f "$U" ] || ! grep -q '<horizontal_fov>1.9198622</horizontal_fov>' "$U"; then
  say "2/5 배 URDF 만들기 (처음 한 번, 1 분쯤)"
  mkdir -p "$WS/wamv"
  OUT="$U" bash "$LITE/make_wamv_term.sh" lite > "$LOG/urdf.log" 2>&1 || die "URDF 만들기 실패 ($LOG/urdf.log)"
  sed -i -E 's|<width>[0-9]+</width>|<width>1024</width>|; s|<height>[0-9]+</height>|<height>576</height>|; s|<horizontal_fov>[0-9.]+</horizontal_fov>|<horizontal_fov>1.9198622</horizontal_fov>|' "$U"
  grep -q '<horizontal_fov>1.9198622</horizontal_fov>' "$U" || die "카메라 화각을 못 바꿈 ($U)"
else
  say "2/5 배 URDF 있음: $U"
fi

#  3) 가제보
say "3/5 가제보 + 해양누리 월드 ($TPH)"
WDIR="$WS/worlds"; mkdir -p "$WDIR"
cp -f "$TPH/haeyangnuri.sdf" "$WDIR/haeyangnuri.sdf"      # 한글 경로를 피해 ASCII 경로로 (run_haeyang.sh 와 같음)
if [ -z "${MESA_D3D12_DEFAULT_ADAPTER_NAME:-}" ] && [ -x /usr/lib/wsl/lib/nvidia-smi ]; then
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA         # WSLg 가 CPU 렌더(llvmpipe)로 빠지는 것 막기
fi
GZ="--render-engine-server ogre --render-engine-gui ogre"
ros2 launch "$TPH/haeyang.launch.py" world:="$WDIR/haeyangnuri" urdf:="$U" "extra_gz_args:=$GZ" \
     x:=0 y:=-32 yaw:=1.5708 > "$LOG/world.log" 2>&1 &
echo "  기다리는 중: ground truth 오도메트리 (최대 180 s)"
ok=0
for i in $(seq 1 90); do
  sleep 2
  if timeout 4 ros2 topic echo --once /wamv/sensors/position/ground_truth_odometry > /dev/null 2>&1; then ok=1; break; fi
done
[ $ok = 1 ] || { stop_all; die "ground truth 가 안 나옴 ($LOG/world.log)"; }
echo "  월드 뜸 ($((i*2)) s)"

#  4) 인지·국소계획 스택
say "4/5 인지·국소계획 스택 (dock:=$DOCK)"
PYTHONNOUSERSITE=1 ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py dock:="$DOCK" > "$LOG/kaboat.log" 2>&1 &
sleep 12
for nd in vrx_simulink_bridge vrx_docking_detector vrx_search_target vrx_rw_front buoy_avoidance_node; do
  pgrep -f "$WS/install/.*/$nd" > /dev/null || { stop_all; die "노드 $nd 가 안 떴음 ($LOG/kaboat.log)"; }
done
echo "  스택 뜸 (노드 $(pgrep -fc "$WS/install/") 개)"

#  5) 배 풀기
say "5/5 배 풀기"
zero_thrust
for k in 1 2 3; do gz topic -t /vrx/release -m gz.msgs.Empty -p "" > /dev/null 2>&1; sleep 1; done

trap 'say "끝냄 — 추력 0 · 스택 · 가제보 정리 (20 초쯤 걸림)"; zero_thrust; stop_all; exit 0' INT TERM
cat <<MSG

==================================================================================
 준비 끝.  ROS_DOMAIN_ID=$ROS_DOMAIN_ID   도킹 표식 $DOCK   기록 $LOG
 이제 Windows MATLAB 에서
   1) matlab_scripts_and_model/term_project_script_1.m 실행 (GCS 창이 뜸)
   2) term_project_simulink_1.slx 를 열고 Run
 끝내려면 이 터미널에서 Ctrl+C
==================================================================================
MSG
wait
