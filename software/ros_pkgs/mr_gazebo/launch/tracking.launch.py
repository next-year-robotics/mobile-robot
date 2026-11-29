"""Hardware-free tracking stack for the isolated Stage B range."""

import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node, SetParameter
from mr_bringup.launch_common import (
    build_follow,
    build_marker_track,
    build_twist_mux,
    share,
)


def generate_launch_description():
    work = Path(os.environ["MR_TRACKING_RUN"])
    nodes = [
        SetParameter(name="use_sim_time", value=True),
        ExecuteProcess(
            cmd=[
                "gz",
                "sim",
                "-s",
                "-r",
                "--headless-rendering",
                "--seed",
                os.environ.get("MR_TRACKING_SEED", "0"),
                str(work / "range.sdf"),
            ]
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": (work / "robot.urdf").read_text()}],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": share("mr_gazebo", "config", "bridge.yaml")}],
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[share("mr_bringup", "config", "ekf.yaml")],
        ),
        Node(package="mr_gazebo", executable="cmd_watchdog"),
        Node(
            package="aruco_opencv",
            executable="aruco_tracker_autostart",
            name="aruco_tracker",
            parameters=[
                share("mr_aruco", "config", "aruco_tracker.yaml"),
                {"marker_size": float(os.environ["MR_TRACKING_MARKER"])},
            ],
        ),
        *build_twist_mux(),
        *build_marker_track(0),
    ]
    if os.environ.get("MR_PERSON_LAUNCH"):
        nodes.append(
            ExecuteProcess(
                cmd=[
                    "ros2",
                    "launch",
                    "mr_person",
                    os.environ["MR_PERSON_LAUNCH"],
                    "use_sim_time:=true",
                    "with_follow:=true",
                    "det_model_path:=" + os.environ["MR_DETECT_MODEL"],
                    "reid_model_path:=" + os.environ["MR_REID_MODEL"],
                ]
            )
        )
    else:
        nodes += build_follow(enabled_on_start=False)
    return LaunchDescription(nodes)
