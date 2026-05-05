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

    tracker_topic_name = {
        "sub_camera_units_topic_name": "/autoaim/camera/units",
        "sub_odom_units_topic_name": "/autoaim/odom/units",
        "sub_camera2odom_topic_name": "/autoaim/transform/camera2odom",
        "sub_recognitions_topic_name": "/recognition_package/autoaim/camera/units",
        "sub_camera_info_topic_name": "/camera/front/camera_info",
        "pub_odom_units_topic_name": "/tracker/cv_model/odom_units",
        "pub_odom_tracked_units_topic_name": "/tracker/cv_model/odom_tracked_units"
    }

    tracker_node = ComposableNodeContainer(
        name='tracker_node',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::CV_Model',
                name='CV_Model',
                parameters=[filter_config, tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::NormalSpinning_Model',
                name='NormalSpinning_Model',
                parameters=[filter_config, tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::NormalSpinning_Model_pekf',
                name='NormalSpinning_Model_pekf',
                parameters=[filter_config, tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
        ],
        output='both',
        ros_arguments=['--log-level', 'info'],
        on_exit=launch.actions.Shutdown()
    )

    return LaunchDescription([recognition_node])