"""vrx_kaboat.launch.py — KABOAT 종합임무 인지·국소계획 스택을 VRX 해양누리 월드에 띄운다 (Simulink 연동용).

역할 분담 (텀프로젝트: PX4 없음)
  Simulink  : WP 제공 · 미션 판단(Stateflow) · 제어 · 추력 배분
              통신은 9주차 W09_1_vrx.slx 와 **같은 토픽·같은 약속** (goal_enu 발행, /vfh/command 는 ENU 로 받음)
  이 런치    : 인지와 국소 계획. 원본 NUC 노드를 **수정 없이** 띄우고 VRX 값만 덮어쓴다
              원본 노드의 /vfh/* 출력(NED)은 /kaboat/vfh/* 로 돌려 vrx_simulink_bridge 가 ENU 로 바꿔 낸다

뜨는 노드
  vrx_state_bridge      오도메트리 → /usv/state/{heading, position_ned}   (goal·mode 는 내지 않음)
  vrx_cloud_leveler     라이다 → /vrx/points_level (롤·피치 보정, z = 수면 위 높이)
                        + /vrx/points_buoy_roi (자세 적응 ROI: 롤·피치·상하동요로 보정한 z 가 -1.2~0.0 인 점만, 좌표는 원래 값) — 2026-11-25
  vrx_simulink_bridge   W09 약속 ↔ 원본 약속: goal_enu→goal_ned, /kaboat/vfh/command(NED)→/vfh/command(ENU),
                        /usv/cmd/* (std_msgs) ↔ /fmu/* (px4_msgs), 도킹 목표 → /usv/docking/target (월드 ENU)
  buoy_avoidance        [mode 5] 원본. 게이트 → /vfh/command, /vfh/oa_flag
  collision_avoidance   [mode 3] 원본. 아크 회피 → /vfh/command, /vfh/oa_flag
  vrx_placard_detector  [mode 4] 표식 → /docking/target_bay_idx
  vrx_docking_detector  [mode 4 + detect_on] 원본을 감싼 것. 베이 검출·잠금 → /fmu/in/docking_test_param

  ※ 로이터링(mode 2, buoy_loiter_handoff) 은 넣지 않았다.

파라미터 적용 순서 (뒤가 앞을 덮어씀)
  충돌회피 : 원본 collision_avoidance.launch.py 의 COLA_PARAMS → config/cola_vrx.yaml
  도킹     : 원본 docking_ransac_ver2_launch.py 의 DOCKING_PARAMS → config/docking_vrx.yaml
  부표     : 원본 buoy_params.yaml → config/buoy_params_vrx.yaml → config/calib_vrx.yaml

실행
  ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py mode:=3                 # W09 모델 그대로 — 충돌회피
  ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py mode:=5                 # W09 모델 그대로 — 부표 게이트
  ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py dock:=r                 # 해양누리 표식: r 빨강 세모(동) · g 초록 원(가운데) · b 파랑 네모(서)
  ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py dock_color:=red dock_shape:=circle   # 임의 조합 (dock 을 안 줄 때만)
    mode 는 Simulink 가 /usv/cmd/operation_mode (Int32) 를 내기 전까지만 쓰인다
  ros2 launch kaboat_vrx_bridge vrx_kaboat.launch.py adaptive_roi:=false    # 부표 ROI 를 예전 고정 z 띠로
"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

LIDAR_RAW = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
LIDAR_LEVEL = '/vrx/points_level'
LIDAR_BUOY_ROI = '/vrx/points_buoy_roi'
# 자세 적응 ROI 를 쓸 때 부표 노드의 고정 z 문턱(라이다 기준)은 풀어 둔다 — 높이 거르기는 leveler 가 이미 함
BUOY_ADAPTIVE = {'lidar_topic': LIDAR_BUOY_ROI,
                 'z_min_m': -10.0, 'z_max_m': 10.0,
                 'buoy_top_max_z_m': 10.0, 'buoy_top_min_z_m': -10.0, 'buoy_bottom_max_z_m': 10.0}
CAMERA = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
# 원본 노드의 명령(NED)은 여기로 → vrx_simulink_bridge 가 ENU 로 바꿔 /vfh/* 로 (W09 모델이 받는 곳)
VFH_OUT = [('/vfh/command', '/kaboat/vfh/command'), ('/vfh/oa_flag', '/kaboat/vfh/oa_flag')]
# 부표 노드는 vrx_rw_front 를 거친다 (2026-11-26): 모드는 rw_front 가 주고, 명령은 rw_front 가 골라 /kaboat/vfh/* 로
BUOY_IO = [('/vfh/command', '/kaboat/buoy/command'), ('/vfh/oa_flag', '/kaboat/buoy/oa_flag'),
           ('/fmu/out/operation_mode', '/rw_front/buoy_mode')]


def _dict_from_launch(pkg, fname, var):
    """원본 런치파일 안의 파라미터 딕셔너리를 그대로 읽어 온다 (값을 여기 복사하지 않기 위해)."""
    path = os.path.join(get_package_share_directory(pkg), 'launch', fname)
    spec = importlib.util.spec_from_file_location(f'_orig_{var}', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return dict(getattr(mod, var))


def generate_launch_description():
    mine = get_package_share_directory('kaboat_vrx_bridge')
    buoy = get_package_share_directory('buoy_avoidance_pkg')
    cola_params = _dict_from_launch('auto_usv_pkg', 'collision_avoidance.launch.py', 'COLA_PARAMS')
    dock_params = _dict_from_launch('ugv_docking_pkg', 'docking_ransac_ver2_launch.py', 'DOCKING_PARAMS')
    cfg = lambda f: os.path.join(mine, 'config', f)

    # dock:=r/g/b → 해양누리 표식 짝 (색·모양). 비었으면 dock_color / dock_shape 그대로
    DOCK_COLOR = PythonExpression(["{'r': 'red', 'g': 'green', 'b': 'blue'}.get('",
                                   LaunchConfiguration('dock'), "'.strip().lower(), '", LaunchConfiguration('dock_color'), "')"])
    DOCK_SHAPE = PythonExpression(["{'r': 'triangle', 'g': 'circle', 'b': 'square'}.get('",
                                   LaunchConfiguration('dock'), "'.strip().lower(), '", LaunchConfiguration('dock_shape'), "')"])

    return LaunchDescription([
        DeclareLaunchArgument('dock', default_value='',
                              description='해양누리 도킹 표식 줄임: r 빨강 세모 · g 초록 원 · b 파랑 네모 (주면 dock_color/dock_shape 무시)'),
        DeclareLaunchArgument('dock_color', default_value='green',
                              description='도킹 목표 표식 색: red/green/blue/yellow/orange'),
        DeclareLaunchArgument('dock_shape', default_value='circle',
                              description='도킹 목표 표식 모양: triangle/square/circle'),
        DeclareLaunchArgument('search_color', default_value='red',
                              description='탐색 구간에서 돌 부표 색: red/green (우현선회) · yellow (좌현선회)'),
        DeclareLaunchArgument('adaptive_roi', default_value='true',
                              description='부표 라이다 ROI 를 배 롤·피치에 맞춰 기울일지 (false = 예전 고정 z 띠)'),
        DeclareLaunchArgument('ca', default_value='rw',
                              description='mode 3 충돌회피 노드: rw = rolling window A* (2026-11-26 기본) · arc = 원본 아크 회피'),
        DeclareLaunchArgument('jev', default_value='true',
                              description='Jev(OpenRouter) 감독 노드 — 관찰 모드(기록만, 동작 불변). 키 OPENROUTER_API_KEY 없으면 state 만 기록'),
        DeclareLaunchArgument('trap_test', default_value='false',
                              description='시험 전용: maze 에서 일부러 갇힘·맴돌기 주입 (vrx_trap_injector). 미션 시행엔 false'),
        DeclareLaunchArgument('mode', default_value='-1',
                              description='Simulink 가 /usv/cmd/operation_mode 를 내기 전 모드 (3 충돌회피 · 5 부표 · 4 도킹 · -1 없음)'),
        # ~/.local 의 numpy 2.x 가 시스템 scipy 1.8 을 깨뜨린다 — 이 런치 안에서만 사용자 패키지를 끈다
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
        # 도킹 노드가 import 하는 scikit-learn — 시스템에 없어서 ~/capstone_ws/pylib 에 따로 둠 (sudo 없이)
        #   NUC 처럼 시스템에 깔려면:  sudo apt install python3-sklearn   (그러면 이 줄은 지워도 됨)
        SetEnvironmentVariable('PYTHONPATH', os.environ.get('KABOAT_PYLIB', os.path.expanduser('~/capstone_ws/pylib')) + ':' + os.environ.get('PYTHONPATH', '')),   # run_all.sh 가 KABOAT_PYLIB=<작업공간>/pylib 로 줌

        # RViz 한 화면용 정적 TF (2026-12-04) — 고정 좌표계를 map 으로 두면 라이다·부표·도킹·rw 가 함께 보인다
        #   map → world_enu : rw_planner 의 경로/마커 좌표계. 해양누리는 원점 0 이라 rw 좌표 = 월드 동·북 → 항등
        #   wamv/base_link → wamv/wamv/base_link : VRX 의 map → wamv/base_link(= ground truth, 확인함)와
        #     센서 TF 트리 뿌리(wamv/wamv/base_link)가 이름만 달라 끊겨 있던 것을 잇는다 → 항등
        #   (rw 의 debug.publish_tf 는 계속 false — 켜면 라이다 좌표계 부모가 둘이 된다)
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_map_world_enu',
             arguments=['--frame-id', 'map', '--child-frame-id', 'world_enu']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_wamv_base_link',
             arguments=['--frame-id', 'wamv/base_link', '--child-frame-id', 'wamv/wamv/base_link']),

        Node(package='kaboat_vrx_bridge', executable='vrx_state_bridge', name='vrx_state_bridge',
             output='screen', parameters=[{'publish_goal': False, 'publish_mode': False}]),
        Node(package='kaboat_vrx_bridge', executable='vrx_cloud_leveler', name='vrx_cloud_leveler',
             output='screen', parameters=[{'in_topic': LIDAR_RAW, 'out_topic': LIDAR_LEVEL,
                                           'roi_topic': LIDAR_BUOY_ROI}]),
        Node(package='kaboat_vrx_bridge', executable='vrx_simulink_bridge', name='vrx_simulink_bridge',
             output='screen',
             parameters=[{'default_mode': ParameterValue(LaunchConfiguration('mode'), value_type=int)}]),

        # mode 5 — 부표 게이트. 카메라 투영 외재값이 라이다 원래 좌표 기준이라 수평화 전 점군을 쓴다
        #   adaptive_roi:=true (기본) — leveler 가 수면 위 높이로 거른 점(좌표는 원래 값)을 받는다
        Node(package='buoy_avoidance_pkg', executable='buoy_avoidance_node', name='buoy_avoidance',
             output='screen', emulate_tty=True,
             parameters=[os.path.join(buoy, 'config', 'buoy_params.yaml'),
                         cfg('buoy_params_vrx.yaml'), cfg('calib_vrx.yaml'), BUOY_ADAPTIVE],
             remappings=BUOY_IO, condition=IfCondition(LaunchConfiguration('adaptive_roi'))),
        Node(package='buoy_avoidance_pkg', executable='buoy_avoidance_node', name='buoy_avoidance',
             output='screen', emulate_tty=True,
             parameters=[os.path.join(buoy, 'config', 'buoy_params.yaml'),
                         cfg('buoy_params_vrx.yaml'), cfg('calib_vrx.yaml')],
             remappings=BUOY_IO, condition=UnlessCondition(LaunchConfiguration('adaptive_roi'))),

        # mode 3 — 충돌회피 (원본, /livox/lidar 를 수평 점군으로 리매핑)
        Node(package='auto_usv_pkg', executable='collision_avoidance_node_livox',
             name='collision_avoidance_node_livox', output='screen', emulate_tty=True,
             parameters=[cola_params, cfg('cola_vrx.yaml')],
             remappings=[('/livox/lidar', LIDAR_LEVEL)] + VFH_OUT,
             condition=LaunchConfigurationEquals('ca', 'arc')),
        # mode 3 — rolling window 국소 지도 + A* (NUC rolling_window_planner_pkg 원본, VRX 값은 rw_vrx.yaml)
        #   원본에는 operation_mode 게이팅이 없어서 vrx_rw_front 가 앞뒤를 막는다 (2026-11-26):
        #   모드 3 일 때만 점군(+ RANSAC 직선 가짜 점)을 넘기고, 모드 3 일 때만 명령을 /kaboat/vfh/* 로 넘긴다
        Node(package='rolling_window_planner_pkg', executable='rw_planner_node', name='rw_planner',
             output='screen', emulate_tty=True,
             parameters=[os.path.join(get_package_share_directory('rolling_window_planner_pkg'), 'config', 'rw_planner.yaml'),
                         cfg('rw_vrx.yaml')],
             remappings=[('/livox/lidar', '/vrx/points_rw'),
                         # trap_test:=true 면 계획기 출력이 주입기를 거친다 (/kaboat/rw_raw/* → 주입기 → /kaboat/rw/*)
                         ('/vfh/command', PythonExpression(["'/kaboat/rw_raw/command' if '", LaunchConfiguration('trap_test'), "' == 'true' else '/kaboat/rw/command'"])),
                         ('/vfh/oa_flag', PythonExpression(["'/kaboat/rw_raw/oa_flag' if '", LaunchConfiguration('trap_test'), "' == 'true' else '/kaboat/rw/oa_flag'"]))],
             condition=LaunchConfigurationEquals('ca', 'rw')),
        Node(package='kaboat_vrx_bridge', executable='vrx_rw_front', name='vrx_rw_front',
             output='screen', emulate_tty=True,
             parameters=[{'in_cloud': LIDAR_LEVEL, 'out_cloud': '/vrx/points_rw',
                          'buoy_arbiter': ParameterValue(PythonExpression(["'", LaunchConfiguration('ca'), "' == 'rw'"]),
                                                         value_type=bool)}]),
        #   ↑ ca:=arc 여도 띄운다 — 부표 노드 모드·명령이 이 노드를 거치기 때문 (arc 는 /kaboat/vfh/* 에 직접 씀)

        # mode 2 — 탐색(로이터): 지정 색 원통 부표의 월드 중심 + 선회 방향 → Simulink Loitering (2026-11-26)
        Node(package='kaboat_vrx_bridge', executable='vrx_search_target', name='vrx_search_target',
             output='screen',
             parameters=[{'target_color': LaunchConfiguration('search_color'), 'image_topic': CAMERA.replace('/image_raw', '/optical/image_raw'),
                          'cloud_topic': LIDAR_LEVEL, 'calib_file': cfg('calib_vrx.yaml')}]),
        # mode 4 — 도킹: 표식 → 목표 베이 번호 → 라이다 베이 검출·잠금
        Node(package='kaboat_vrx_bridge', executable='vrx_placard_detector', name='vrx_placard_detector',
             output='screen',
             parameters=[{'image_topic': CAMERA,
                          'target_color': DOCK_COLOR,
                          'target_shape': DOCK_SHAPE}]),
        Node(package='kaboat_vrx_bridge', executable='vrx_docking_detector', name='docking_lidar_ransac_detector',
             output='screen', emulate_tty=True,
             parameters=[dock_params, cfg('docking_vrx.yaml')],
             remappings=[('/livox/lidar', LIDAR_LEVEL)]),
        # AI 감독 (2026-12-01) — Jev 1.14 에 1 Hz 로 stuck/action/risk 를 묻고 /jev/* 발행 + ~/capstone_ws/logs/jev/*.csv 기록만
        #   관찰 모드: 어떤 제어·계획 토픽에도 쓰지 않는다
        Node(package='kaboat_vrx_bridge', executable='vrx_jev_supervisor', name='vrx_jev_supervisor',
             output='screen', condition=IfCondition(LaunchConfiguration('jev'))),
        # 시험 전용 갇힘 주입기 (2026-12-01) — trap_test:=true 일 때만
        Node(package='kaboat_vrx_bridge', executable='vrx_trap_injector', name='vrx_trap_injector',
             output='screen', condition=IfCondition(LaunchConfiguration('trap_test'))),
    ])
