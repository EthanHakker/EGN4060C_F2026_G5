
"""Launch three HSR robots with independent ROS/Gazebo topics."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("hsr_description")
    gz_launch = os.path.join(
        get_package_share_directory("ros_gz_sim"),
        "launch", "gz_sim.launch.py"
    )

    world = LaunchConfiguration("world")
    resource_path = (
        os.path.dirname(pkg)
        + os.pathsep
        + os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    )

    actions = [
        DeclareLaunchArgument(
            "world",
            default_value=os.path.join(
                pkg, "worlds", "hsr_test_world.sdf"
            )
        ),
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH", resource_path
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={
                "gz_args": ["-r ", world],
                "on_exit_shutdown": "true",
            }.items()
        ),
    ]

    robots = [
        ("hsr_1", "0.0", "0.0"),
        ("hsr_2", "1.5", "0.0"),
        ("hsr_3", "-1.5", "0.0"),
    ]

    for name, x, y in robots:
        description = ParameterValue(
            Command([
                "xacro ",
                PathJoinSubstitution([
                    pkg, "urdf", "hsr_multi.urdf.xacro"
                ]),
                " robot_namespace:=", name,
            ]),
            value_type=str,
        )

        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace=name,
                output="screen",
                parameters=[{
                    "robot_description": description,
                    "use_sim_time": True,
                    "frame_prefix": name + "/",
                }],
            )
        )

        actions.append(
            Node(
                package="ros_gz_sim",
                executable="create",
                namespace=name,
                output="screen",
                arguments=[
                    "-name", name,
                    "-topic", f"/{name}/robot_description",
                    "-x", x,
                    "-y", y,
                    "-z", "0.01",
                    "-Y", "0.0",
                ],
            )
        )

    actions.append(
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            parameters=[{
                "config_file": os.path.join(
                    pkg, "config", "ros_gz_bridge_multi.yaml"
                ),
                "use_sim_time": True,
            }],
        )
    )

    return LaunchDescription(actions)
