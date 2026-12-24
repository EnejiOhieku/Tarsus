"""Map a room with Tarsus while you drive it.

    ros2 launch tarsus_bringup slam.launch.py
    ros2 run tarsus_bringup teleop                                 in a second terminal
    ros2 run nav2_map_server map_saver_cli -f my_room              when the map looks good

Takes the same router:= and rviz:= as tarsus.launch.py. SLAM never moves the robot.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ours = PathJoinSubstitution([FindPackageShare('tarsus_slam'), 'config', 'slam_toolbox.yaml'])
    here = FindPackageShare('tarsus_bringup'); slam = PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('router', default_value='true', description='Start a Zenoh router here'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('params', default_value=ours, description='Settings file for slam_toolbox'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_zenoh_cpp'),
        GroupAction([IncludeLaunchDescription(PathJoinSubstitution([here, 'launch', 'tarsus.launch.py']), launch_arguments={'router': LaunchConfiguration('router'), 'rviz': 'false', 'depth': 'true'}.items())]),      # in a group, or its rviz:=false would count here too
        Node(package='tarsus_slam', executable='odometry', output='screen'),
        Node(package='tarsus_slam', executable='scan', output='screen'),
        IncludeLaunchDescription(slam, launch_arguments={'use_sim_time': 'false', 'slam_params_file': LaunchConfiguration('params')}.items()),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')), arguments=['-d', PathJoinSubstitution([here, 'rviz', 'slam.rviz'])]),
    ])
