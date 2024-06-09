from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
   return LaunchDescription([
      Node(
      package='rune',
      namespace='',
      executable='recognition_node',
      name='recognition_node'
      ),
      Node(
         package='rune',
         namespace='',
         executable='test_node',
         name='test_node'
      )
   ])
