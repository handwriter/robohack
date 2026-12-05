"""Драйвер штатной походки Unitree: /cmd_vel -> HighCmd, HighState -> /odom, /imu/data, TF.

    ros2 launch go1_hardware highlevel_driver.launch.py                      # пробный режим
    ros2 launch go1_hardware highlevel_driver.launch.py enable_motion:=true  # робот двигается
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution(
        [FindPackageShare('go1_hardware'), 'config', 'highlevel_driver.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_motion', default_value='false',
            description='true: отправлять HighCmd роботу; false: ничего не отправлять'),
        DeclareLaunchArgument(
            'local_ip', default_value='192.168.123.16',
            description='адрес головного Jetson на eth0'),
        Node(
            package='go1_hardware',
            executable='go1_highlevel_driver',
            name='go1_highlevel_driver',
            output='screen',
            parameters=[config, {
                'enable_motion': ParameterValue(
                    LaunchConfiguration('enable_motion'), value_type=bool),
                'local_ip': LaunchConfiguration('local_ip'),
            }],
        ),
    ])
