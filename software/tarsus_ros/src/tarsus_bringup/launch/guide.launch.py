"""Tarsus goes by itself: places, exploring, finding things, following people. Needs pip install onnxruntime.

    ros2 launch tarsus_bringup guide.launch.py                      then set a goal in RViz, or:
    ros2 topic pub --once /guide/ask std_msgs/String "data: find ball"
    ros2 launch tarsus_bringup guide.launch.py network:=true        the trained network does the walking

Export TOKENHARBOR_API_KEY first to ask in free words. Takes the same router:= and rviz:= as tarsus.launch.py. It makes its own
map; do not run it together with other nodes that drive.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    here = FindPackageShare('tarsus_bringup'); value = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('router', default_value='true', description='Start a Zenoh router here'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('network', default_value='false', description='Let the trained network do the walking'),
        DeclareLaunchArgument('model', default_value='deepseek-v4.1-flash:free', description='The language model of the assistant'),
        DeclareLaunchArgument('address', default_value='https://tokenharbor.ai/v1', description='Its service'),
        DeclareLaunchArgument('pictures', default_value='true', description='Send camera pictures to that service'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_zenoh_cpp'),
        GroupAction([IncludeLaunchDescription(PathJoinSubstitution([here, 'launch', 'tarsus.launch.py']), launch_arguments={'router': value('router'), 'rviz': 'false', 'depth': 'true', 'walk': value('network')}.items())]),
        Node(package='tarsus_guide', executable='guide', output='screen', parameters=[{'network': ParameterValue(value('network'), value_type=bool), 'model': value('model'), 'address': value('address'), 'pictures': ParameterValue(value('pictures'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(value('rviz')), arguments=['-d', PathJoinSubstitution([here, 'rviz', 'guide.rviz'])]),
    ])
