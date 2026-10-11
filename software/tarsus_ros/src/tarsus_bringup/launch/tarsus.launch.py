"""
Tarsus top-level bringup launch file.

Usage:
    ros2 launch tarsus_bringup tarsus.launch.py

Planned nodes:
    - tarsus_ik_bridge    : Zenoh ↔ ROS 2 bridge for locomotion commands
    - tarsus_vision       : Vision pipeline (camera + ToF depth → PointCloud2)
    - tarsus_telemetry    : Battery, IMU, servo state publisher
    - robot_state_publisher: URDF joint state visualization
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock",
    )

    return LaunchDescription([
        use_sim_time_arg,
        LogInfo(msg="🦀 Tarsus bringup — launching robot nodes..."),

        # TODO: Add nodes as packages are developed:
        #
        # Node(
        #     package="tarsus_ik_bridge",
        #     executable="ik_bridge_node",
        #     name="ik_bridge",
        #     parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        # ),
        # Node(
        #     package="tarsus_vision",
        #     executable="vision_node",
        #     name="vision",
        # ),
        # Node(
        #     package="robot_state_publisher",
        #     executable="robot_state_publisher",
        #     parameters=[{"robot_description": "..."}],  # load URDF
        # ),
    ])
