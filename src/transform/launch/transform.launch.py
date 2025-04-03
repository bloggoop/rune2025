import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node

def generate_launch_description():
    filter_config = os.path.join(
        get_package_share_directory('tracker'), 'config', 'filter_params.yaml')
    
    transform_topic_name = {
        "sub_camera_units_topic_name": "/autoaim/camera/units",
        "pub_odom_units_topic_name": "/autoaim/odom/units",
        "pub_camera2odom_topic_name": "/autoaim/transform/camera2odom",
        "pub_debug_time_match_yaw_topic_name": "/autoaim/debug/odom/yaw",
        "pub_debug_time_match_pitch_topic_name": "/autoaim/debug/odom/pitch",
        "source_frame": "camera_frame",
        "target_frame": "odom_frame"
    }

    transform_node = ComposableNodeContainer(
        name='transform_node',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::CV_Model',
                name='CV_Model',
                parameters=[filter_config, transform_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::NormalSpinning_Model',
                name='NormalSpinning_Model',
                parameters=[filter_config, transform_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::OutpostSpinning_Model',
                name='OutpostSpinning_Model',
                parameters=[filter_config, transform_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
        ],
        output='both',
        ros_arguments=['--log-level', 'info'],
        on_exit=launch.actions.Shutdown()
    )

    return LaunchDescription([transform_node])