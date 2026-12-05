"""Низкоуровневый драйвер Go1: LowState -> /lowstate, /lowcmd_bare -> защита Unitree -> LowCmd.

    ros2 launch go1_hardware lowlevel_driver.launch.py        # только слушает порт 8090
    # Только на кране, с инструктором и аварийной остановкой:
    ros2 launch go1_hardware lowlevel_driver.launch.py enable_motion:=true idle_frames:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def flag(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def generate_launch_description():
    config = PathJoinSubstitution(
        [FindPackageShare('go1_hardware'), 'config', 'lowlevel_driver.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_motion', default_value='false',
            description='true: отправлять LowCmd контроллеру; false: только слушать'),
        DeclareLaunchArgument(
            'idle_frames', default_value='false',
            description='без команды слать кадры mode=0 с нулевыми коэффициентами'),
        DeclareLaunchArgument(
            'allow_startup_packet', default_value='false',
            description='разрешить сервис ~/request_telemetry'),
        DeclareLaunchArgument(
            'local_ip', default_value='192.168.123.16',
            description='адрес головного Jetson на eth0'),
        DeclareLaunchArgument(
            'peer_ip', default_value='192.168.123.10',
            description='адрес контроллера; 127.0.0.1 — стенд с go1_fake_controller'),
        Node(
            package='go1_hardware',
            executable='go1_lowlevel_driver',
            name='go1_lowlevel_driver',
            output='screen',
            parameters=[config, {
                'enable_motion': flag('enable_motion'),
                'idle_frames': flag('idle_frames'),
                'allow_startup_packet': flag('allow_startup_packet'),
                'local_ip': LaunchConfiguration('local_ip'),
                'peer_ip': LaunchConfiguration('peer_ip'),
            }],
        ),
    ])
