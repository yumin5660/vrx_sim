"""vrx_buoy.launch.py — KABOAT buoy_avoidance_pkg(원본 그대로)를 VRX 해양누리 월드에 붙인다.

뜨는 노드:
    vrx_state_bridge    오도메트리 → /usv/state/{heading,position_ned,goal_ned}, /fmu/out/operation_mode
    buoy_avoidance      원본 노드. 파라미터 = 원본 buoy_params.yaml → buoy_params_vrx.yaml → calib_vrx.yaml
    vfh_test_follower   (follower:=true 일 때만) /vfh/command → 좌·우 추력. Simulink 대신 쓰는 시험용

먼저 가제보를 띄우고 배를 풀어 둘 것:
    cd ~/capstone_ws/src/term_project/TP_haeyang && export GZ_PARTITION=hy1 && bash run_haeyang.sh lite gui
    export GZ_PARTITION=hy1; gz topic -t /vrx/release -m gz.msgs.Empty -p ""

실행:
    ros2 launch kaboat_vrx_bridge vrx_buoy.launch.py                    # 인지 + 계획 + 시험용 추종기
    ros2 launch kaboat_vrx_bridge vrx_buoy.launch.py follower:=false    # Simulink 를 붙일 때
    ros2 run rqt_image_view rqt_image_view /buoy/overlay_image/compressed

주의:
  * PYTHONNOUSERSITE=1 로 띄운다 — ~/.local 의 numpy 2.x 가 시스템 scipy 1.8 을 깨뜨린다 (이 런치 안에서만 적용)
  * /vfh/command 의 angular.z 는 **절대 NED** 선수각. 9주차 Simulink 이음새는 ENU 를 기대하므로 붙일 때 변환할 것
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    orig = get_package_share_directory('buoy_avoidance_pkg')
    mine = get_package_share_directory('kaboat_vrx_bridge')
    goal_e = LaunchConfiguration('goal_east')
    goal_n = LaunchConfiguration('goal_north')

    return LaunchDescription([
        DeclareLaunchArgument('follower', default_value='true', description='시험용 추종기를 띄울지'),
        DeclareLaunchArgument('goal_east', default_value='0.0', description='부표가 없을 때 향할 경유점 (ENU 동)'),
        DeclareLaunchArgument('goal_north', default_value='10.0', description='부표가 없을 때 향할 경유점 (ENU 북) — 기본 WP1'),
        DeclareLaunchArgument('operation_mode', default_value='5', description='5 = 부표 모드 (노드가 발행하는 모드)'),
        SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),

        Node(package='kaboat_vrx_bridge', executable='vrx_state_bridge', name='vrx_state_bridge', output='screen',
             parameters=[{'goal_east': ParameterValue(goal_e, value_type=float),
                          'goal_north': ParameterValue(goal_n, value_type=float),
                          'operation_mode': ParameterValue(LaunchConfiguration('operation_mode'), value_type=int)}]),

        Node(package='buoy_avoidance_pkg', executable='buoy_avoidance_node', name='buoy_avoidance',
             output='screen', emulate_tty=True,
             parameters=[os.path.join(orig, 'config', 'buoy_params.yaml'),
                         os.path.join(mine, 'config', 'buoy_params_vrx.yaml'),
                         os.path.join(mine, 'config', 'calib_vrx.yaml')]),

        Node(package='kaboat_vrx_bridge', executable='vfh_test_follower', name='vfh_test_follower',
             output='screen', condition=IfCondition(LaunchConfiguration('follower'))),
    ])
