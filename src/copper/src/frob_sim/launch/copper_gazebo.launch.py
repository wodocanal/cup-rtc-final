"""Generate a fresh Copper field, open Gazebo Harmonic and run the camera mission."""

import os
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    share = Path(get_package_share_directory("frob_sim"))
    sys.path.insert(0, str(Path(get_package_prefix("frob_sim")) / "lib/frob_sim"))
    # OpenCV imports mutate Qt paths. Gazebo must use the system Qt plugins.
    gazebo_env = {
        key: val for key, val in os.environ.items()
        if not (key.startswith("QT_") and "/cv2/" in val)
    }
    from copper_world import generate_world

    run = Path(tempfile.mkdtemp(prefix="frob-copper-gz-"))
    world = run / "copper.sdf"
    seed_text = value("seed").strip()
    layout = generate_world(
        world, share / "meshes/robot.stl", int(seed_text) if seed_text else None
    )
    print(f"Gazebo field {world}. Seed: {layout}", flush=True)
    args = ["gz", "sim", "-r"]
    if value("gui").lower() == "false":
        args.extend(["-s", "--headless-rendering"])
    bridge = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/copper/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/copper/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/copper/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
        "/copper/scan_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
    ]
    actions = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", "145"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
        SetEnvironmentVariable("GZ_PARTITION", run.name),
        ExecuteProcess(
            cmd=[*args, str(world)],
            env={**gazebo_env, "GZ_PARTITION": run.name},
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=bridge,
            output="screen",
        ),
        Node(
            package="frob_base",
            executable="filter_scan",
            namespace="copper",
            parameters=[{"use_sim_time": True}],
        ),
    ]
    if value("mission").lower() == "true":
        actions.append(
            Node(
                package="frob_sim",
                executable="copper_mission.py",
                namespace="copper",
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "seed",
                default_value="",
                description="Empty shuffles IDs, integer repeats a field",
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "mission", default_value="true", choices=["true", "false"]
            ),
            OpaqueFunction(function=start),
        ]
    )
