"""The laptop's side of Tarsus. The robot, real or simulated, joins by itself.

    ros2 launch tarsus_bringup tarsus.launch.py                  Zenoh router, robot model, depth in metres, RViz
    ros2 launch tarsus_bringup tarsus.launch.py router:=false    when Lair or something else is the router
    ros2 launch tarsus_bringup tarsus.launch.py rviz:=false
    ros2 launch tarsus_bringup tarsus.launch.py walk:=true       the trained network walks, see tarsus_walk

Every terminal needs RMW_IMPLEMENTATION=rmw_zenoh_cpp. This file sets it for the nodes it starts.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    on = lambda name: IfCondition(LaunchConfiguration(name))
    model = PathJoinSubstitution([FindPackageShare('tarsus_description'), 'urdf', 'tarsus.urdf.xacro'])
    # ROS's router ignores the multicast search that the robot and Lair use to find it, unless told otherwise
    override = ';'.join(filter(None, [os.environ.get('ZENOH_CONFIG_OVERRIDE'), 'scouting/multicast/enabled=true']))
    return LaunchDescription([
        DeclareLaunchArgument('router', default_value='true', description='Start a Zenoh router here'),
        DeclareLaunchArgument('depth', default_value='true', description='Turn depth into metres and points'),
        DeclareLaunchArgument('walk', default_value='false', description='Let the trained network walk, on /walk/cmd_vel'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_zenoh_cpp'),
        Node(package='rmw_zenoh_cpp', executable='rmw_zenohd', condition=on('router'), additional_env={'ZENOH_CONFIG_OVERRIDE': override}, output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': ParameterValue(Command(['xacro ', model]), value_type=str)}]),
        Node(package='tarsus_depth', executable='depth', condition=on('depth'), output='screen'),
        Node(package='tarsus_walk', executable='walk', condition=on('walk'), output='screen'),
        Node(package='rviz2', executable='rviz2', condition=on('rviz'), arguments=['-d', PathJoinSubstitution([FindPackageShare('tarsus_bringup'), 'rviz', 'tarsus.rviz'])]),
    ])
