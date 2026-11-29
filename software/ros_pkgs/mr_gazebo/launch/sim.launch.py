"""Gazebo 집 월드에 막내를 띄우고 실물 스택을 그대로 붙인다.

Gazebo가 맡는 것은 하드웨어 자리뿐이다(바퀴 · 라이다 · IMU · 앞 카메라 · 탑뷰 카메라 · 팔 관절).
그 위의 EKF(ekf.yaml) · twist_mux(twist_mux.yaml) · ArUco 검출(aruco_tracker.yaml) · AMCL/SLAM · Nav2(nav2_params.yaml)는
mr_bringup의 설정과 빌더를 바탕으로, Nav2 진행 판정과 코스트맵 대기 시간만 시뮬레이션에 맞춘다.

    ros2 launch mr_gazebo sim.launch.py                      # 저장 지도 + AMCL + Nav2
    ros2 launch mr_gazebo sim.launch.py slam:=true spawn_yaw:=0.0   # 지도 만들기(slam_toolbox + Nav2)
    ros2 launch mr_gazebo sim.launch.py gui:=true rviz:=true

부스 쪽(errand_nav · 브리지 · 팔 데몬)은 mobile-robot-booth의 scripts/run_gz.sh가 이 위에 띄운다.
도메인은 부스 시뮬레이션과 같이 ROS_DOMAIN_ID=77, LOCALHOST로 돌린다.
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mr_bringup.launch_common import build_nav2, build_slam, build_twist_mux, share
from mr_gazebo import robot, world

CACHE = Path('~/.cache/mr_gazebo').expanduser()


def _nav2_params() -> str:
    base = Path(share('mr_bringup', 'config', 'nav2_params.yaml'))
    config = yaml.safe_load(base.read_text(encoding='utf-8'))
    controller = config['controller_server']['ros__parameters']
    # 목표 위치에 도착한 뒤 정렬하는 회전도 진행이다. 움직임이 없을 때는 기존 12초 제한을 유지한다.
    controller['progress_checker'].update(
        plugin='nav2_controller::PoseProgressChecker',
        required_movement_radius=0.10,
        required_movement_angle=0.12,
    )
    # 2배속에서 코스트맵의 5 Hz 갱신이 한 차례 밀려도 FollowPath를 중단하지 않는다.
    controller['costmap_update_timeout'] = 0.8
    path = CACHE / 'nav2_sim.yaml'
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    return str(path)


def _setup(context, *args, **kwargs):
    del args, kwargs
    arg = lambda n: LaunchConfiguration(n).perform(context)
    slam = arg('slam') == 'true'
    world_path = world.build(CACHE, float(arg('rtf') or 1.0))
    urdf = robot.build()
    (CACHE / 'maknae_gz.urdf').write_text(urdf, encoding='utf-8')
    hx, hy, hyaw = world.HOME
    sx = float(arg('spawn_x') or hx)
    sy = float(arg('spawn_y') or hy)
    syaw = float(arg('spawn_yaw')) if arg('spawn_yaw') else hyaw
    sim = {'use_sim_time': True}

    gz_server = ['gz', 'sim', '-s', '-r', '-v', '2']
    if arg('gui') != 'true':
        gz_server.append('--headless-rendering')
    nodes = [
        ExecuteProcess(cmd=gz_server + [str(world_path)], name='gz_server', output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen', parameters=[{'robot_description': urdf, **sim}]),
        TimerAction(period=2.0, actions=[Node(
            package='ros_gz_sim', executable='create', name='spawn_maknae', output='screen',
            arguments=['-world', world.WORLD, '-name', robot.MODEL, '-topic', 'robot_description',
                       '-x', f'{sx}', '-y', f'{sy}', '-z', '0.003', '-Y', f'{syaw}'])]),
        ExecuteProcess(cmd=['python3', '-m', 'mr_gazebo.grasp_init'], name='grasp_init', output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             parameters=[{'config_file': share('mr_gazebo', 'config', 'bridge.yaml'), **sim}]),
        Node(package='mr_gazebo', executable='cmd_watchdog', name='cmd_watchdog', output='screen'),
        # 실물 build_base(ekf=True)의 EKF와 같은 노드·설정. 바퀴(/odom) + 자이로(/imu/data) → odom → base_footprint
        # 시작 상태만 출발 자세로 준다: odom이 월드(= 지도) 좌표에서 시작해, 부스 errand_nav가 기억하는 odom 자리를
        # 그대로 Nav2(map) 목표로 보내도 맞는다(실물 부스는 SLAM 지도가 로봇을 켠 자리에서 시작해 같은 효과였다).
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[share('mr_bringup', 'config', 'ekf.yaml'), sim,
                         {'initial_state': [sx, sy, 0.0, 0.0, 0.0, syaw] + [0.0] * 9}]),
        Node(package='aruco_opencv', executable='aruco_tracker_autostart', name='aruco_tracker', output='screen',
             parameters=[share('mr_aruco', 'config', 'aruco_tracker.yaml'), {'marker_size': 0.08, **sim}]),
    ]
    nodes += build_twist_mux()
    nav2_params = _nav2_params()
    if slam:
        nodes += build_slam(use_sim_time=True)
        nodes += build_nav2(params_file=nav2_params, slam=True, use_sim_time=True)
    else:
        map_file = arg('map') or share('mr_gazebo', 'config', 'house_map.yaml')
        nodes += build_nav2(params_file=nav2_params, map_file=map_file, slam=False, use_sim_time=True)
        nodes.append(TimerAction(period=8.0, actions=[Node(
            package='mr_gazebo', executable='initial_pose', name='initial_pose', output='screen',
            parameters=[{'x': sx, 'y': sy, 'yaw': syaw, **sim}])]))
    if arg('gui') == 'true':
        nodes.append(TimerAction(period=3.0, actions=[ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '1'], name='gz_gui')]))
    if arg('rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                          arguments=['-d', share('mr_bringup', 'rviz', 'nav2.rviz')], parameters=[sim]))
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        SetEnvironmentVariable('GZ_PARTITION', 'maknae'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        DeclareLaunchArgument('slam', default_value='false', description='true: slam_toolbox로 지도를 만든다'),
        DeclareLaunchArgument('map', default_value='', description='저장 지도 yaml(비우면 mr_gazebo/config/house_map.yaml)'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rtf', default_value='1.0', description='Gazebo 실시간 비율 목표(발표 시연은 2.0: 이동 구간이 두 배 빠르다)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument('spawn_yaw', default_value=''),
        OpaqueFunction(function=_setup),
    ])
