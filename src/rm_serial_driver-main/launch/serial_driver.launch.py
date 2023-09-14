import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess,RegisterEventHandler,LogInfo
from launch.event_handlers import (OnExecutionComplete, OnProcessExit,
                                OnProcessIO, OnProcessStart, OnShutdown)
from launch.substitutions import EnvironmentVariable
def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('rm_serial_driver'), 'config', 'serial_driver.yaml')

    serial_node = Node(
        package='rm_serial_driver',
        executable='rm_serial_driver_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[config],
        respawn=True,
        respawn_delay=5
        
    )
    # restart_node = ExecuteProcess(
    #     output='screen',
    #     cmd=['ros2','launch' ,'rm_serial_driver','serial_driver.launch.py'],
    # )

    return LaunchDescription([serial_node
                            # ,RegisterEventHandler(
                            # OnProcessExit(
                            #     target_action=rm_serial_driver_node,
                            #     on_exit=[LogInfo(msg=(EnvironmentVariable(name='USER'),
                            # 'Node error,Try to restart')),restart_node] )
                            # )
                           ])
