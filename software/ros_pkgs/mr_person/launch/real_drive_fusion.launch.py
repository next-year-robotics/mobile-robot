"""실물 로봇 동적 주행 시험용 퓨전 풀스택 런치.

A/B 공정 비교 원칙(experiment_design 4.1):
  - 베이스·카메라·아루코·라이다·twist_mux·Xbox 패드는 mr_bringup.launch_common과
    100% 동일한 구성을 사용한다.
  - 기존 mr_aruco/follow_node는 한 줄도 수정하지 않고 marker_track:=/target_track으로
    리맵해 /follow/enable 서비스도 기준선(mr_bringup/follow.launch.py)과 동일하게 유지한다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from mr_bringup.launch_common import (
    build_aruco_tracker, build_base, build_camera, build_description,
    build_lidar, build_marker_track, build_teleop, build_twist_mux, share,
)


def _setup(context, *args, **kwargs):
    del args, kwargs
    nodes = build_description()
    if LaunchConfiguration('base').perform(context) == 'true':
        nodes += build_base(
            serial_device=LaunchConfiguration('serial_device').perform(context),
            ekf=LaunchConfiguration('ekf').perform(context) == 'true')
    if LaunchConfiguration('camera').perform(context) == 'true':
        nodes += build_camera(
            video_device=LaunchConfiguration('video_device').perform(context))
        nodes += build_aruco_tracker()
    if LaunchConfiguration('lidar').perform(context) == 'true':
        nodes += build_lidar(
            lidar_device=LaunchConfiguration('lidar_device').perform(context))
    nodes += build_marker_track(
        marker_id=int(LaunchConfiguration('marker_id').perform(context)))
    nodes += build_twist_mux()
    if LaunchConfiguration('teleop').perform(context) == 'true':
        nodes += build_teleop()

    nodes.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share('mr_person', 'launch', 'person_fusion.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'target_marker_id': LaunchConfiguration('marker_id').perform(context),
            'det_model_path': LaunchConfiguration('det_model_path').perform(context),
            'reid_model_path': LaunchConfiguration('reid_model_path').perform(context),
            'pose_model_path': LaunchConfiguration('pose_model_path').perform(context),
            'classifier_params_path': LaunchConfiguration('classifier_params_path').perform(context),
            'schedule_mode': LaunchConfiguration('schedule_mode').perform(context),
            'with_follow': LaunchConfiguration('with_follow').perform(context),
            'feedforward': LaunchConfiguration('feedforward').perform(context),
            'enabled_on_start': LaunchConfiguration('enabled_on_start').perform(context),
        }.items(),
    ))
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('marker_id', default_value='0'),
        DeclareLaunchArgument('video_device', default_value=''),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_device', default_value=''),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('base', default_value='true'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true'),
        DeclareLaunchArgument('det_model_path', default_value=''),
        DeclareLaunchArgument('reid_model_path', default_value=''),
        DeclareLaunchArgument('pose_model_path', default_value=''),
        DeclareLaunchArgument('classifier_params_path', default_value=''),
        DeclareLaunchArgument('schedule_mode', default_value='adaptive'),
        DeclareLaunchArgument('with_follow', default_value='true'),
        DeclareLaunchArgument('feedforward', default_value='false'),
        DeclareLaunchArgument('enabled_on_start', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
