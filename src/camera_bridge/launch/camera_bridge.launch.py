import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node

def generate_launch_description():
# ---------------------------------------- camera bridge config ---------------------------------------- #
    camera_bridge_config = os.path.join(
        get_package_share_directory('camera_bridge'), 'config', 'camera_bridge.yaml')
    
    HIK123_config = {
      "exposure_time": 1500.0, # can be changed
      "gain": 16.0, # can be changed
      "camera_acsn": 'DA0498835', # shouldn't be changed
      "camera_namespace": 'camera_bridge/HIK123', # shouldn't be changed
      "use_sensor_data_qos": True,
      "fps": 10.0
    }
# ---------------------------------------- ComposableNode ---------------------------------------- #
    camera_bridge = ComposableNodeContainer(
        name='camera_bridge_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='camera_bridge',
                plugin='CameraBridge::HIK',
                name='HIK123',
                parameters=[HIK123_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            # ComposableNode(
            #     package='camera_bridge',
            #     plugin='CameraBridge::HIK',
            #     name='HIK3',
            #     parameters=[camera_bridge_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     )
        ],
        output='both',
        on_exit=launch.actions.Shutdown()
    )

    return LaunchDescription([camera_bridge])