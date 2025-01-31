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
    camera_bridge_config = os.path.join(
    get_package_share_directory('camera_bridge'), 'config', 'camera_bridge.yaml')

    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    reco_sub_pub_topic_name = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'sub_pub_topic_name.yaml')

    HIK_Main_config = {
      "exposure_time": 2000.0,
      "gain": 16.0,
      "camera_acsn": 'DA0710001',
      "camera_namespace": 'camera_bridge',
      "use_sensor_data_qos": True,
      "fps": 160.0,
      "use_callback": False,
      "use_record": False,
      "record_fps": 10,
      "record_quality": 100
    }

    HIK_Main_Recognition_config = {
        "sub_image_topic_name": "/camera_bridge/HIK_Main/image",
        "sub_camera_info_topic_name": "/camera_bridge/HIK_Main/camera_info",
        "pub_armors_topic_name": "/autoaim/camera/units",
        "debug": {
            "debug": True,                          # 调试模式
            "src": False,                           # 显示原图
            "rec": True,                            # 显示识别图
            "classifier_input": False,              # 显示数字识别输入
            "lightbar_area": False,                 # 显示面积筛除
            "lightbar_fit_degree": False,           # 显示拟合度筛除
            "lightbar_angle": False,                # 显示角度筛除
            "lightbar_h_w_ratio": False,            # 显示长宽比筛除
            "enemy_lightbar": False,                # 显示敌方灯条
            "perpendicularity": False,              # 显示垂直度筛除
            "angle_diff": False,                    # 显示灯条对角度筛除
            "length_ratio": False,                  # 显示灯条对长度比筛除
            "dist_length_ratio": False,             # 显示灯条对距离比筛除
            'classifier': True,                     # 显示数字识别
        },
        "is_use_buffer": True,
    }

    HIK_Main_Recognition_config_1 = {
        "sub_image_topic_name": "/camera_bridge/HIK_Main/image",
        "sub_camera_info_topic_name": "/camera_bridge/HIK_Main/camera_info",
        "pub_armors_topic_name": "/autoaim/camera/units/c",
        "debug": {
            "debug": True,                          # 调试模式
            "src": False,                           # 显示原图
            "rec": True,                            # 显示识别图
            "classifier_input": False,              # 显示数字识别输入
            "lightbar_area": False,                 # 显示面积筛除
            "lightbar_fit_degree": False,           # 显示拟合度筛除
            "lightbar_angle": False,                # 显示角度筛除
            "lightbar_h_w_ratio": False,            # 显示长宽比筛除
            "enemy_lightbar": False,                # 显示敌方灯条
            "perpendicularity": False,              # 显示垂直度筛除
            "angle_diff": False,                    # 显示灯条对角度筛除
            "length_ratio": False,                  # 显示灯条对长度比筛除
            "dist_length_ratio": False,             # 显示灯条对距离比筛除
            'classifier': True,                     # 显示数字识别
        },
        "is_use_buffer": True,
    }

    HIK_Main_Recognition_config_2 = {
        "sub_image_topic_name": "/camera_bridge/HIK_Main/image",
        "sub_camera_info_topic_name": "/camera_bridge/HIK_Main/camera_info",
        "pub_armors_topic_name": "/autoaim/camera/units/cc",
        "debug": {
            "debug": True,                          # 调试模式
            "src": False,                           # 显示原图
            "rec": True,                            # 显示识别图
            "classifier_input": False,              # 显示数字识别输入
            "lightbar_area": False,                 # 显示面积筛除
            "lightbar_fit_degree": False,           # 显示拟合度筛除
            "lightbar_angle": False,                # 显示角度筛除
            "lightbar_h_w_ratio": False,            # 显示长宽比筛除
            "enemy_lightbar": False,                # 显示敌方灯条
            "perpendicularity": False,              # 显示垂直度筛除
            "angle_diff": False,                    # 显示灯条对角度筛除
            "length_ratio": False,                  # 显示灯条对长度比筛除
            "dist_length_ratio": False,             # 显示灯条对距离比筛除
            'classifier': True,                     # 显示数字识别
        },
        "is_use_buffer": True,
    }

    recognition_node = ComposableNodeContainer(
        name='recognition',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='camera_bridge',
                plugin='CameraBridge::HIK',
                name='HIK_Main',
                parameters=[HIK_Main_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='HIK_Main_0',
                parameters=[HIK_Main_Recognition_config, recognition_config, reco_sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='HIK_Main_1',
                parameters=[HIK_Main_Recognition_config_1, recognition_config, reco_sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            # ComposableNode(
            #     package='recognition_package',
            #     plugin='rm::RecognitionNode',
            #     name='HIK_Main_2',
            #     parameters=[HIK_Main_Recognition_config_2, recognition_config, reco_sub_pub_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
        ],
        output='both',
        ros_arguments=['--log-level', 'info'],
        on_exit=launch.actions.Shutdown()
    )

    return LaunchDescription([recognition_node])
