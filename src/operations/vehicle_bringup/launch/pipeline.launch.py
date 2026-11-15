"""Starts the driverless pipeline.

    ros2 launch vehicle_bringup pipeline.launch.py
    ros2 launch vehicle_bringup pipeline.launch.py camera:=false lidar:=false can_interface:=none

Processes started:
  cortex_pipeline     every cortex node, composed in one process
  ros2_socketcan      bridges the CAN bus to /from_can_bus and /to_can_bus (unless
                      can_interface is none)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

# Each section owns the parameters of its nodes in <package>/config/params.yaml.
PACKAGES_WITH_PARAMETERS = [
    'cortex_lucid_camera',
    'cortex_rslidar',
    'cortex_mcu_interface',
    'cortex_perception',
    'cortex_mapping',
    'cortex_planning',
    'cortex_control',
]

# Value of the can_interface argument that means "do not start the CAN bridge".
NO_CAN_INTERFACE = 'none'


def is_true(context, launch_argument):
    return LaunchConfiguration(launch_argument).perform(context).lower() in ('true', '1', 'yes')


def launch_setup(context):
    parameter_files = [
        os.path.join(get_package_share_directory(package), 'config', 'params.yaml')
        for package in PACKAGES_WITH_PARAMETERS
    ]

    pipeline_flags = []
    if not is_true(context, 'camera'):
        pipeline_flags.append('--no-camera')
    if not is_true(context, 'lidar'):
        pipeline_flags.append('--no-lidar')

    actions = [
        # No name is given on purpose: a name here would rename every node in the process.
        Node(
            package='vehicle_bringup',
            executable='cortex_pipeline',
            arguments=pipeline_flags,
            parameters=parameter_files,
            output='screen',
            emulate_tty=True,
        )
    ]

    can_interface = LaunchConfiguration('can_interface').perform(context)
    if can_interface.lower() != NO_CAN_INTERFACE:
        actions.append(
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('ros2_socketcan'),
                        'launch',
                        'socket_can_bridge.launch.xml',
                    )
                ),
                launch_arguments={'interface': can_interface}.items(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera', default_value='true',
            description='Run the LUCID camera driver. Set false for bag replay or simulation.'),
        DeclareLaunchArgument(
            'lidar', default_value='true',
            description='Run the RoboSense LiDAR driver. Set false for bag replay or simulation.'),
        DeclareLaunchArgument(
            'can_interface', default_value='can0',
            description='SocketCAN interface to bridge. Set to none to run without a CAN bus.'),
        OpaqueFunction(function=launch_setup),
    ])
