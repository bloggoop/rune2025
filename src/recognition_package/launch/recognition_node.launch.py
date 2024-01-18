'''
Author: Vergissmeinnicht zjz0@outlook.com
Date: 2023-10-29 20:58:05
LastEditors: Vergissmeinnicht zjz0@outlook.com
LastEditTime: 2023-11-30 23:00:00
FilePath: src/recognition_package/launch/recognition_node.launch.py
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
    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    sub_pub_topic_name = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'sub_pub_topic_name.yaml')

    recognition_node = ComposableNodeContainer(
        name='recognition_node',
        namespace='',
        package='recognition_package',
        executable='recognition_module',
        parameters=[recognition_config, sub_pub_topic_name],
        composable_node_descriptions=[
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='RecognitionNode',
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        respawn=True,
        respawn_delay=5
    )

    return LaunchDescription([recognition_node])
