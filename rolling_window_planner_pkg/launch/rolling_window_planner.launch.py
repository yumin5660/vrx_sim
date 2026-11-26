#!/usr/bin/env python3
"""rolling window 국소 계획기 단독 시험 런치.

데이터 흐름 (기존 collision_avoidance.launch.py 와 같은 토픽 규약)
    /fmu/out/*  → pos_trans → /usv/state/{position_ned,heading,goal_ned}
    /livox/lidar + /usv/state/* → rw_planner → /vfh/command, /vfh/oa_flag
    /vfh/*      → px4_cmd_pub → /fmu/in/{offboard_control_mode,trajectory_setpoint}

operation_mode gating 없음: 입력이 살아 있으면 항상 명령을 낸다.
⚠️ collision_avoidance.launch.py / Integrated_colA_docking 와 동시에 띄우지 말 것.

실행
    ros2 launch auto_usv_pkg lidar_system.launch.py                          # 터미널 1
    ros2 launch rolling_window_planner_pkg rolling_window_planner.launch.py planner:=astar
    ros2 launch rolling_window_planner_pkg rolling_window_planner.launch.py planner:=rrtstar
    # 고정 목표: goal_source:=relative goal_x:=30 goal_y:=0   (시작 자세 기준 전방 30 m)
    #           goal_source:=ned goal_x:=<N> goal_y:=<E>
    # bag 재생: use_sim_time:=true launch_px4_cmd:=false  (+ ros2 bag play <bag> --clock)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_PLANNER_ALIAS = {'astar': 'astar', 'a*': 'astar', 'a_star': 'astar',
                  'rrtstar': 'rrtstar', 'rrt*': 'rrtstar', 'rrt_star': 'rrtstar'}


def _planner_node(context):
    raw = LaunchConfiguration('planner').perform(context).strip().lower()
    if raw not in _PLANNER_ALIAS:
        raise RuntimeError(f"planner:={raw} — astar(a*) 또는 rrtstar(rrt*) 중 하나")
    params_file = LaunchConfiguration('params_file').perform(context)
    overrides = {
        'planner.type': _PLANNER_ALIAS[raw],
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true',
    }
    src = LaunchConfiguration('goal_source').perform(context)
    if src:
        overrides['goal.source'] = src
    for key in ('goal_x', 'goal_y'):
        v = LaunchConfiguration(key).perform(context)
        if v:
            overrides['goal.' + key[-1]] = float(v)
    return [Node(
        package='rolling_window_planner_pkg', executable='rw_planner_node', name='rw_planner',
        output='screen', emulate_tty=True, parameters=[params_file, overrides])]


def generate_launch_description():
    share = get_package_share_directory('rolling_window_planner_pkg')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='astar',
                              description='astar (a*) | rrtstar (rrt*)'),
        DeclareLaunchArgument('goal_source', default_value='',
                              description='topic | ned | relative (비우면 yaml 값)'),
        DeclareLaunchArgument('goal_x', default_value='', description='ned: N / relative: 전방 [m]'),
        DeclareLaunchArgument('goal_y', default_value='', description='ned: E / relative: 좌측 [m]'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('launch_pos_trans', default_value='true'),
        DeclareLaunchArgument('launch_px4_cmd', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'rw_planner.yaml')),
        Node(package='auto_usv_pkg', executable='pos_trans', name='pos_trans',
             output='screen', emulate_tty=True,
             parameters=[params_file, {'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('launch_pos_trans'))),
        Node(package='auto_usv_pkg', executable='px4_cmd_pub', name='cmd_msg_pub_px4',
             output='screen', emulate_tty=True,
             parameters=[params_file, {'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('launch_px4_cmd'))),
        OpaqueFunction(function=_planner_node),
    ])
