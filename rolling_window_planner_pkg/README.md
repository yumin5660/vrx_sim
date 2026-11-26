# rolling_window_planner_pkg

rolling window 점유 격자 + A* / RRT* 국소 계획 + pure pursuit. **단독 시험용** 제어기 (operation_mode gating 없음).
설계 배경: Obsidian `01_Projects/rolling window 기반 장애물 회피.md`

## 실행
```bash
ros2 launch auto_usv_pkg lidar_system.launch.py                                   # 터미널 1
ros2 launch rolling_window_planner_pkg rolling_window_planner.launch.py planner:=astar     # 또는 planner:=rrtstar
```
- 목표: 기본은 PX4 미션 WP(`/usv/state/goal_ned`). 고정 목표는 `goal_source:=relative goal_x:=30 goal_y:=0`(시작 자세 기준 전방 30 m) 또는 `goal_source:=ned goal_x:=<N> goal_y:=<E>`
- 함께 뜨는 노드: `pos_trans`, `px4_cmd_pub` (auto_usv_pkg 그대로). `collision_avoidance.launch.py`와 동시에 띄우지 말 것.
- bag 재생: `use_sim_time:=true launch_px4_cmd:=false` + `ros2 bag play <bag> --clock` (도메인 77 권장)
- RViz: Fixed Frame `world_enu`, `/rw_planner/grid`, `/rw_planner/path`, `/rw_planner/markers`, `/livox/lidar`

## 토픽
| 입력 | 출력 |
|---|---|
| `/usv/state/position_ned`, `/usv/state/heading`, `/usv/state/goal_ned`, `/livox/lidar` | `/vfh/command` (linear.x=u, angular.z=절대 NED yaw), `/vfh/oa_flag` |

- 정상 주행·도착 정지·경로 없음 정지: `oa_flag=True`
- 위치/헤딩/클라우드 0.5 s 끊김, 목표 없음: `u=0`, `oa_flag=False` (기존 노드와 같은 규약)

## 폐루프 가짜 시험
```bash
export ROS_DOMAIN_ID=77
ros2 launch rolling_window_planner_pkg rolling_window_planner.launch.py planner:=astar goal_source:=ned goal_x:=30 goal_y:=0 launch_pos_trans:=false
python3 tools/fake_boat_sim.py --scenario wall    # 또는 u
```
파라미터 설명은 `config/rw_planner.yaml`.
