'''
Author: Vergissmeinnicht zjz0@outlook.com
Date: 2023-10-29 20:58:05
LastEditors: Vergissmeinnicht zjz0@outlook.com
LastEditTime: 2023-10-30 23:53:26
FilePath: /Sentry_AutoSystem/src/recognition_package/launch/recognition_node.launch.py
Description: 

Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
'''
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
# from launch.event_handlers import (OnExecutionComplete, OnProcessExit,
#                                 OnProcessIO, OnProcessStart, OnShutdown)
# from launch.substitutions import EnvironmentVariable

def generate_launch_description():
    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    armor_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'armor_params.yaml')
    pretreat_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'pretreat_params.yaml')

    recognition_node = Node(
        package='recognition_package',
        executable='recognition_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[recognition_config, armor_config, pretreat_config],
        respawn=True,
        respawn_delay=5
        
    )

    return LaunchDescription([recognition_node])