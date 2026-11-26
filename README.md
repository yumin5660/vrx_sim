# vrx_full_mission — KABOAT 종합임무(텀프로젝트) 전 구간을 VRX 해양누리 월드에서 돌리는 ROS 2 패키지 모음

- 실차 NUC(`ansl1@NUC15 U7:~/usv_260921_ws/src`)의 인지·국소계획 노드 + VRX 어댑터(`kaboat_vrx_bridge`)
- 텀프로젝트 역할 분담: **PX4 없음.** WP 제공 · 미션 판단(Stateflow) · 제어 · 추력 배분은 **Simulink**
  (`MATLAB6캡스톤2\TermProject	erm_project_script_1.m` → `term_project_simulink_1.slx`)
- 전 구간 launch 하나: `ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py` (기본 `mode:=-1` = Simulink 가 모드를 낼 때까지 대기, `search_color:=red|green|yellow`)
- 2026-11-26 M6: 출발 → 종료 게이트 493.4 s, 전 구간 무접촉

## 1. 폴더 (2026-11-26 에 한 폴더로 모음)

| 경로 | 무엇 | 원본? |
|---|---|---|
| `kaboat_vrx_bridge` | VRX 어댑터 · 전 구간 launch · VRX 설정 — 아래 표 | 새로 만든 것 |
| `buoy_avoidance_pkg` | 부표 회피. GitHub `colored_buoy_avoidance` (브랜치 `nuc-ff26e49`) 에서 복사 + VRX 수정(`core.py`, launch, `config/vrx.yaml`) | 원 clone 은 `~/capstone_ws/src/colored_buoy_avoidance` 에 그대로 (`COLCON_IGNORE`) |
| `auto_usv_pkg` | 충돌회피 `collision_avoidance_node_livox` 등 (`ca:=arc`) | NUC 복사본 (수정 없음) |
| `rolling_window_planner_pkg` | 장애물 구간 rolling window A* (`ca:=rw`, 기본) | NUC 복사본 (수정 없음) |
| `ugv_docking_pkg` | 도킹 검출 `docking_3bay_pc2_ransac_flight_ver2` 등 | NUC 복사본 (수정 없음) |
| `px4_msgs` | 실차 px4_msgs (OperationMode · ForDockingMission · DockingTestParam 포함) | NUC 복사본 |
| `tools/` | 시험·판정 스크립트 (`mission_prep.sh`, `mission_stop.sh`, `rec_track.py`, `eval_*.py` …). 패키지 아님 | TermProject `TP_mission`·`TP_test` 의 사본 |
| (저장소 밖) `~/capstone_ws/pylib` | scikit-learn 1.1.3 (도킹 노드 import 용, sudo 없이 따로 둠) | — |
| (저장소 밖) `~/capstone_ws/src/term_project` | 해양누리 월드 (교수님 제공) | — |

## 2. 실행

```bash
# 터미널 1 — 가제보 (비대화형 셸이면 MESA 변수를 꼭 직접 줄 것: 빠지면 CPU 렌더로 수 분씩 멈춤)
cd ~/capstone_ws/src/term_project/TP_haeyang && export ROS_DOMAIN_ID=11 GZ_PARTITION=hy1 && bash run_haeyang.sh lite gui
# 터미널 2 — 인지·국소계획 스택
ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py mode:=5 dock_color:=green dock_shape:=circle
# 배 풀기
export GZ_PARTITION=hy1; gz topic -t /vrx/release -m gz.msgs.Empty -p ""
```

- 이어서 MATLAB/Simulink 를 같은 `ROS_DOMAIN_ID=11` 로 붙인다
- 디버그 영상: `ros2 run rqt_image_view rqt_image_view` → `/buoy/overlay_image/compressed`, `/docking/shape_overlay/compressed`

## 3. Simulink 와의 계약 — 9주차 `W09_1_vrx.slx` 와 같은 통신 구조

- 2026-11-22 에 `W09_1_vrx.slx` 를 열어 ROS 2 블록을 직접 확인한 값 그대로 맞춤. **W09 모델을 고치지 않고 붙는다**
- ROS_DOMAIN_ID = 11, QoS 는 모두 Reliable (W09 모델과 같음)

### Simulink 가 내는 것

| 토픽 | 형 | 뜻 | W09 모델에 |
|---|---|---|---|
| `/usv/state/goal_enu` | `geometry_msgs/Point` | 지금 쫓는 WP. **x = 동, y = 북** (월드 ENU). `GoalPublisher` 블록 그대로 | 있음 |
| `/wamv/thrusters/{left,right,bow}/thrust` | `std_msgs/Float64` [N] | 추력 | 있음 |
| `/usv/cmd/operation_mode` | `std_msgs/Int32` | 1 WP추종 · 3 충돌회피 · 4 도킹 · 5 부표. **텀프로젝트 Stateflow 가 더할 것.** 안 내면 런치 인자 `mode:=` 값으로 고정 | 없음 (추가) |
| `/usv/cmd/docking_detect` | `std_msgs/Bool` | 도킹 검출 시작 (mode 4 + true). false→true 면 다시 잡음 | 없음 (추가) |

### Simulink 가 받는 것

| 토픽 | 형 | 뜻 | W09 모델에 |
|---|---|---|---|
| `/vfh/command` | `geometry_msgs/Twist` | `linear.x` = 속력 [m/s], `angular.z` = **절대 ENU 방위** [rad] (동 0, 반시계 +). W09 `AvoidSeam/EnuToNed` 가 그대로 NED 로 바꿈 | 있음 |
| `/vfh/oa_flag` | `std_msgs/Bool` | true 일 때만 `/vfh/command` 를 씀 (W09 `Pick`, 나이 < `oa_timeout`) | 있음 |
| `/wamv/sensors/position/ground_truth_odometry` | `nav_msgs/Odometry` | 항법 | 있음 |
| `/usv/docking/target` | `std_msgs/Float64MultiArray` | `[valid, idx_E, idx_N, wp_E, wp_N, approach_psi_enu]` **월드 ENU** (goal_enu 와 같은 약속). valid=1 이면 잠금 완료 | 없음 (추가) |
| `/docking/target_bay_idx` | `std_msgs/Int32` | 표식으로 고른 베이 번호 (왼쪽부터 0), 모르면 −1 | 없음 (추가) |

### 원본 노드 약속과의 차이를 메우는 곳 — `vrx_simulink_bridge`

| W09 약속 | 원본(KABOAT) 약속 | 변환 |
|---|---|---|
| `/usv/state/goal_enu` (x 동, y 북) | `/usv/state/goal_ned` (x 북, y 동) | 축 바꿈 |
| `/vfh/command` angular.z = 절대 **ENU** | 절대 **NED** | 원본 출력을 `/kaboat/vfh/*` 로 리매핑 → ψ_ENU = π/2 − ψ_NED 로 `/vfh/command` 에 |
| 모드 없음 | `/fmu/out/operation_mode` (px4_msgs) | `/usv/cmd/operation_mode` 또는 `mode:=` 기본값 |

실측 (2026-11-22, `gate1`, mode 5): 원본 NED 10.7° → `/vfh/command` ENU 79.3° (합 90.0° 일정), WP2 goal_enu (−20, −14) → goal_ned (−14, −20)

### 도킹 순서 (Stateflow 가 할 일)

1. 도크 남쪽 약 18 m (예: 동 0 · 북 12) 에서 **북향으로 정지 유지**
2. `operation_mode = 4`, `docking_detect = true`
3. `/usv/docking/target` 의 valid 가 1 이 될 때까지 대기 (기준 환경 약 10 s — 점 1500 개 축적 + 1 s 안정)
   - 축적은 배 기준 좌표라 **검출 중에는 배를 세워 둘 것.** 움직이면 벽이 번진다
4. 잠근 idx · wp (월드 ENU) 로 접근 → 순수 옆걸음 진입은 Simulink 3자유도 제어

## 4. 어댑터 노드 (`kaboat_vrx_bridge`)

| 실행 파일 | 하는 일 |
|---|---|
| `vrx_state_bridge` | 오도메트리 → `/usv/state/{heading, position_ned}` (실차 `pos_trans` 대역) |
| `vrx_cloud_leveler` | 라이다를 롤·피치만큼 되돌려 `/vrx/points_level` (z = 평균 수면 위 높이) |
| `vrx_simulink_bridge` | W09 약속 ↔ 원본 약속 (goal_enu→goal_ned, /vfh/command NED→ENU), `/usv/cmd/*` ↔ `/fmu/*` (px4_msgs), 도킹 잠금값을 월드 ENU 로 |
| `vrx_placard_detector` | 표식 색 5 × 모양 3 → `/docking/target_bay_idx` (원본 검출기는 3 조합만 앎) |
| `vrx_docking_detector` | 원본 도킹 검출 노드를 상속해 세 가지만 바꿈 (아래) |
| `vfh_test_follower` + `vrx_buoy.launch.py` | 부표 게이트만 Simulink 없이 시험하던 것 (시험용, Simulink 연동 때는 쓰지 않음) |

## 5. VRX 에 맞추며 바꾼 것과 까닭 (2026-11-22 실측)

| 항목 | 내용 |
|---|---|
| 점군 수평화 | 배가 3° 기울면 10 m 앞 수면이 0.5 m 높아 보여, 배 둘레에 수면 고리 클러스터가 생겼다. 차단벽 본체는 수면 위 0.5 m 뿐이라 높이로 못 갈랐다 → 롤·피치 보정 뒤 수면 반사는 −1.0 ~ −0.2 띠에 모이고 그 위가 빈다 |
| 부표 | 카메라 투영 외재값이 라이다 원래 좌표 기준이라 **수평화 전** 점군을 쓴다. 핀홀 카메라를 어안 모델로 흉내 (k = tan 테일러 계수) |
| 도킹 ① 목표 연결 | 원본은 `bay.target_idx` 가 시작 때 고정 → 표식 검출 결과(`/docking/target_bay_idx`)를 받도록 감쌈 |
| 도킹 ② 순서 | 원본 베이 순서는 고유벡터 부호에 따라 좌우가 바뀔 수 있음 → 라이다 왼쪽→오른쪽으로 정렬 |
| 도킹 ③ 그림자 | 격벽이 7 m 라 12 m 앞에서 안쪽 벽이 격벽 뒤로 3 m 가려짐. 원본 그대로면 **같은 자료 4 회 모두 베이 0 개** → 안쪽 빈 구간을 안쪽 벽으로 메우자 **4 회 모두 3 개**, 오차 동 ≤ 0.7 m · 북 ≤ 0.25 m |
| 도킹 ROI | `y_abs_max` 16 → 22: 배가 20° 틀어지면 끝 베이가 잘려 탈락했음 |
| 충돌회피 | 크기·속도만 WAM-V 로 (안전반경 1.8, 선회율 12 °/s, 예측 5 s). **정지 상태 시험만 했음** — 장애물은 안정적으로 보이나 명령이 회피/직진 사이를 오감. 폐루프(Simulink)로 다시 튜닝 필요 |
| px4_msgs | Simulink 는 표준 메시지만, 원본 노드는 px4_msgs — `vrx_simulink_bridge` 가 변환 |

## 6. 확인한 것

| 기능 | 방법 | 결과 |
|---|---|---|
| 부표 게이트 (mode 5) | 시험용 추종기로 폐루프 2 회 | 게이트 6 쌍 전부 통과 |
| 표식 (mode 4) | `goto.sh dock` 에서 정지 | 파랑 네모 · 초록 원 · 빨강 세모 순서 정확. 목표 green_circle → 1, red_triangle → 2 |
| 도킹 잠금 | 같은 자리, 목표 둘 | 초록(가운데): 동 −0.39 · 북 29.32 (참값 0 · 29.5) / 빨강(동): 동 7.77 · 북 29.56 (참값 8.6 · 29.5) |
| 충돌회피 (mode 3) | `obs_front` · 첫 차단벽 4.5 m 앞에서 정지 | 차단벽을 보고 oa_flag · 감속 · 북쪽 끝으로 선회 명령. 회피/직진 사이 깜빡임 있음 |
