"""
Tarsus top-level bringup launch file.

Usage:
    ros2 launch tarsus_bringup tarsus.launch.py

Nodes:
    - robot_state_publisher: URDF joint state visualization and tf tree
    - tarsus_ik_bridge    : Zenoh <-> ROS 2 bridge for locomotion commands (planned)
    - tarsus_vision       : Vision pipeline (camera + ToF depth -> PointCloud2) (planned)
    - tarsus_telemetry    : Battery, IMU, servo state publisher (planned)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_description_share = FindPackageShare(package="tarsus_description").find("tarsus_description")
    default_model_path = PathJoinSubstitution([pkg_description_share, "urdf", "tarsus.urdf.xacro"])

    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock",
    )
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=default_model_path,
        description="Absolute path to robot urdf.xacro file",
    )

    robot_description = Command(["xacro ", LaunchConfiguration("model")])

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        model_arg,
        LogInfo(msg="🦀 Tarsus bringup — launching robot nodes..."),
        robot_state_publisher_node,
    ])
