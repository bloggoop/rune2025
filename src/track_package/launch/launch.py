from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'track_node',
            default_value='track_node',
            description='Name of the ROS node'
        ),
        Node(
            package='track_package',  # 替换为你的ROS包的名称
            executable='track_node',  # 替换为你的节点可执行文件的名称
            name=LaunchConfiguration('track_node'),
            output='screen',
            emulate_tty=True,
            respawn=True,  # 启用自动重启
            respawn_delay=1,  # 重新启动之前的延迟（以秒为单位）
        ),
    ])
