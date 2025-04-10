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
    
    HIK_Right_config = {
      "exposure_time": 3000.0,
      "gain": 16.0,
      "camera_acsn": 'DA4546710',
      "camera_namespace": 'camera_bridge',
      "use_sensor_data_qos": True,
      "fps": 10.0,
      "use_callback": False,
      "use_record": False,
      "record_fps": 10,
      "record_quality": 100
    }
    
    HIK_Left_config = {
      "exposure_time": 3000.0,
      "gain": 16.0,
      "camera_acsn": 'DA5321050',
      "camera_namespace": 'camera_bridge',
      "use_sensor_data_qos": True,
      "fps": 10.0,
      "use_callback": False,
      "use_record": False,
      "record_fps": 10,
      "record_quality": 100
    }

    HIK_Main_config = {
      "exposure_time": 3000.0,
      "gain": 16.0,
      "camera_acsn": 'DA5321050',
      "camera_namespace": 'camera_bridge',
      "use_sensor_data_qos": True,
      "fps": 200.0,
      "ReverseX": True,
      "ReverseY": True,
      "use_callback": False,
      "use_queue": True,
      "use_camera_stamp": True,
      "use_record": False,
      "record_fps": 10,
      "record_quality": 100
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
                name='HIK_Main',
                parameters=[HIK_Main_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
          #   ComposableNode(
          #       package='camera_bridge',
          #       plugin='CameraBridge::HIK',
          #       name='HIK_Right',
          #       parameters=[HIK_Right_config],
          #       extra_arguments=[{'use_intra_process_comms': True}]
          #       ),
            # ComposableNode(
            #     package='camera_bridge',
            #     plugin='CameraBridge::HIK',
            #     name='HIK_Left',
            #     parameters=[HIK_Left_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     )
        ],
        output='both',
        ros_arguments=['--log-level', 'info'],
        on_exit=launch.actions.Shutdown()
    )

    return LaunchDescription([camera_bridge])