# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('dji_serial_bridge')

    return LaunchDescription([
        DeclareLaunchArgument(
            'device',
            default_value='/dev/ttyTHS1',
            description='Serial device path (e.g. /dev/ttyTHS1 or /dev/ttyUSB0)'),
        DeclareLaunchArgument(
            'baudrate',
            default_value='115200',
            description='Serial baud rate in bits-per-second'),
        DeclareLaunchArgument(
            'debug_log',
            default_value='true',
            description='Log everything'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [pkg_share, 'config', 'dji_bridge_params.yaml']),
            description='Full path to a ROS 2 parameters YAML file'),

        Node(
            package='dji_serial_bridge',
            executable='dji_serial_bridge_node',
            name='dji_serial_bridge',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'device':   LaunchConfiguration('device'),
                    'baudrate': LaunchConfiguration('baudrate'),
                    'debug_log': LaunchConfiguration('debug_log'),
                },
            ],
        ),
    ])
