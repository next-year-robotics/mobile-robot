"""다중센서 사람 추종 퓨전 스택 런치.

A/B 공정 비교 원칙(experiment_design 4.1):
  - follow 노드는 기존 mr_aruco/follow_node를 그대로 쓰되 marker_track:=/target_track으로 remap한다.
  - E4b(속도 앞먹임) 시험 시에만 feedforward:=true로 follow_ff_node를 사용한다.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('mr_person')
    aruco_share = get_package_share_directory('mr_aruco')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('target_marker_id', default_value='0'),
        DeclareLaunchArgument('det_model_path', default_value=''),
        DeclareLaunchArgument('reid_model_path', default_value=''),
        DeclareLaunchArgument('pose_model_path', default_value=''),
        DeclareLaunchArgument('classifier_params_path', default_value=''),
        DeclareLaunchArgument('schedule_mode', default_value='adaptive'),
        DeclareLaunchArgument('with_follow', default_value='false'),
        DeclareLaunchArgument('feedforward', default_value='false'),
        DeclareLaunchArgument('enabled_on_start', default_value='false'),

        Node(
            package='mr_person',
            executable='leg_detect_node',
            name='leg_detect',
            parameters=[
                PathJoinSubstitution([pkg_share, 'config', 'leg_detect.yaml']),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
            output='screen',
        ),
        Node(
            package='mr_person',
            executable='person_detect_node',
            name='person_detect',
            parameters=[
                PathJoinSubstitution([pkg_share, 'config', 'person_detect.yaml']),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'det_model_path': LaunchConfiguration('det_model_path'),
                    'reid_model_path': LaunchConfiguration('reid_model_path'),
                    'pose_model_path': LaunchConfiguration('pose_model_path'),
                    'schedule_mode': LaunchConfiguration('schedule_mode'),
                },
            ],
            output='screen',
        ),
        Node(
            package='mr_person',
            executable='target_fusion_node',
            name='target_fusion',
            parameters=[
                PathJoinSubstitution([pkg_share, 'config', 'target_fusion.yaml']),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'target_marker_id': LaunchConfiguration('target_marker_id'),
                    'classifier_params_path': LaunchConfiguration('classifier_params_path'),
                },
            ],
            output='screen',
        ),
        Node(
            package='mr_aruco',
            executable='follow_node',
            name='follow',
            condition=IfCondition(LaunchConfiguration('with_follow')),
            parameters=[
                PathJoinSubstitution([aruco_share, 'config', 'follow.yaml']),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'enabled_on_start': LaunchConfiguration('enabled_on_start'),
                },
            ],
            remappings=[('marker_track', 'target_track')],
            output='screen',
        ),
        Node(
            package='mr_person',
            executable='follow_ff_node',
            name='follow_ff',
            condition=IfCondition(LaunchConfiguration('feedforward')),
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'enabled_on_start': LaunchConfiguration('enabled_on_start'),
            }],
            output='screen',
        ),
    ])
