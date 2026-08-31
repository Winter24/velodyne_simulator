"""Launch the Velodyne examples in Gazebo Sim Jetty."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from ros_gz_bridge.actions import RosGzBridge


def _launch_gazebo(context, launch_file, world_file):
    headless = LaunchConfiguration("headless").perform(context).lower() in (
        "1",
        "true",
        "yes",
    )
    gz_args = f"-r {'-s ' if headless else ''}{world_file}"
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        )
    ]


def generate_launch_description():
    description_share = get_package_share_directory("velodyne_description")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(description_share, "urdf", "example.urdf.xacro")
    world_file = os.path.join(description_share, "world", "example.sdf")
    bridge_config = os.path.join(description_share, "config", "bridge.yaml")
    rviz_config = os.path.join(description_share, "rviz", "example.rviz")
    robot_description = Command([FindExecutable(name="xacro"), " ", xacro_file])
    resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        [
            os.path.dirname(description_share),
            os.pathsep,
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
        ],
    )

    gazebo = OpaqueFunction(
        function=_launch_gazebo,
        args=[
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py"),
            world_file,
        ],
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_velodyne_example",
        output="screen",
        parameters=[
            {
                "name": "velodyne_description",
                "topic": "/robot_description",
                "z": 0.1,
            }
        ],
    )
    bridge = RosGzBridge(
        bridge_name="velodyne_bridge",
        config_file=bridge_config,
        use_composition=False,
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("headless", default_value="false"),
            resource_path,
            gazebo,
            state_publisher,
            spawn,
            bridge,
            rviz,
        ]
    )
