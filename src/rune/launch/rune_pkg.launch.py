import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
   recognition_config = os.path.join(
      get_package_share_directory('rune'),
      'config',
      'recognition_node.yaml'
      )

   control_config = os.path.join(
      get_package_share_directory('rune'),
      'config',
      'control_node.yaml'
      )

   return LaunchDescription([
      Node(
         package='rune',
         executable='recognition_node',
         namespace='rune',
         name='recognition_node',
         parameters=[recognition_config]
      ),
      Node(
         package='rune',
         executable='transform_node',
         namespace='rune',
         name='transform_node'
      ),
      Node(
         package='rune',
         executable='prediction_node',
         namespace='rune',
         name='prediction_node'
      ),
      Node(
         package='rune',
         executable='control_node',
         namespace='rune',
         name='control_node',
         parameters=[control_config]
      )
   ])