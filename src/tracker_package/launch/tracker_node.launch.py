'''
Author: Vergissmeinnicht zjz0@outlook.com
Date: 2024-01-06 11:00:00
LastEditors: Vergissmeinnicht zjz0@outlook.com
LastEditTime: 2024-01-06 11:00:00
FilePath: src/tracker_package/launch/tracker_node.launch.py
Description: ROS2 launch python script.

Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
'''

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node

def generate_launch_description():
    filter_config = os.path.join(
        get_package_share_directory('tracker_package'), 'config', 'recognition_params.yaml')

    tracker_node = ComposableNodeContainer(
        name='tracker_node',
        namespace='',
        package='tracker_package',
        executable='tracker_module',
        parameters=[filter_config],
        composable_node_descriptions=[
            ComposableNode(
                package='tracker_package',
                plugin='rm::TrackerNode',
                name='tracker_package',
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        respawn=True,
        respawn_delay=5
    )

    return LaunchDescription([tracker_node])
