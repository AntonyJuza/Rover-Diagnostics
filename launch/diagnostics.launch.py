"""
Launch file for rover_diagnostics.
Starts the diagnostics node with configurable parameters.

Usage:
  ros2 launch rover_diagnostics diagnostics.launch.py
  ros2 launch rover_diagnostics diagnostics.launch.py dashboard_port:=9090
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument('wheel_base', default_value='0.23',
                              description='Distance between left and right wheels (m)'),
        DeclareLaunchArgument('wheel_radius', default_value='0.045',
                              description='Wheel radius (m)'),
        DeclareLaunchArgument('dashboard_port', default_value='8080',
                              description='HTTP port for the web dashboard'),
        DeclareLaunchArgument('update_rate', default_value='10.0',
                              description='Dashboard data update rate (Hz)'),

        Node(
            package='rover_diagnostics',
            executable='diagnostics_node',
            name='rover_diagnostics',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'wheel_base':     LaunchConfiguration('wheel_base'),
                'wheel_radius':   LaunchConfiguration('wheel_radius'),
                'dashboard_port': LaunchConfiguration('dashboard_port'),
                'update_rate':    LaunchConfiguration('update_rate'),
            }],
        ),
    ])
